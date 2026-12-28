"""Validate saved map metadata and preserve trinary unknown cells."""

from datetime import datetime
import math
from pathlib import Path
import shutil
from tempfile import NamedTemporaryFile

from PIL import Image
import yaml


FREE_THRESHOLD = 0.196


def read_map(path):
    """Resolve a map and reject invalid metadata before starting Nav2."""
    path = Path(path).expanduser().resolve()
    try:
        with path.open('rb') as stream:
            metadata = yaml.safe_load(stream)
    except yaml.YAMLError as error:
        raise ValueError(f'地图 YAML 无法解析: {path}: {error}') from error
    if not isinstance(metadata, dict):
        raise ValueError(f'地图 YAML 必须是字典: {path}')
    image_name = metadata.get('image')
    if not isinstance(image_name, str) or not image_name.strip():
        raise ValueError('地图 image 必须是非空路径')
    image = Path(image_name).expanduser()
    if not image.is_absolute():
        image = path.parent / image
    if not image.is_file():
        raise ValueError(f'地图图像不存在: {image}')
    try:
        free = float(metadata['free_thresh'])
        occupied = float(metadata['occupied_thresh'])
        resolution = float(metadata['resolution'])
    except (KeyError, TypeError, ValueError, OverflowError) as error:
        raise ValueError('地图必须包含有效的 free_thresh、occupied_thresh 和 resolution') from error
    if not (0.0 < free < occupied < 1.0):
        raise ValueError('地图阈值必须满足 0 < free_thresh < occupied_thresh < 1')
    if not math.isfinite(resolution) or resolution <= 0.0:
        raise ValueError('地图 resolution 必须是大于 0 的有限数值')
    origin = metadata.get('origin')
    try:
        valid_origin = (isinstance(origin, list) and len(origin) == 3
                        and all(math.isfinite(float(value)) for value in origin))
    except (TypeError, ValueError, OverflowError):
        valid_origin = False
    if not valid_origin:
        raise ValueError('地图 origin 必须包含三个有限数值')
    if metadata.get('mode', 'trinary') not in ('trinary', 'scale', 'raw'):
        raise ValueError('地图 mode 必须是 trinary、scale 或 raw')
    negate = metadata.get('negate', 0)
    if not isinstance(negate, (int, str)):
        raise ValueError('地图 negate 必须是整数')
    try:
        int(negate)
    except ValueError as error:
        raise ValueError('地图 negate 必须是整数') from error
    return path, metadata, image


def has_unsafe_unknowns(metadata, image):
    """Conservatively reject ambiguous gray 205 when it would load as free."""
    try:
        with Image.open(image) as source:
            source.load()
            if (metadata.get('mode', 'trinary') != 'trinary' or int(metadata.get('negate', 0))
                    or float(metadata['free_thresh']) < (255.0 - 205.0) / 255.0):
                return False
            gray = source if source.mode == 'L' else source.convert('L')
            return gray.histogram()[205] > 0
    except (OSError, ValueError, Image.DecompressionBombError) as error:
        raise ValueError(f'地图图像无法解码: {image}: {error}') from error


def validate_map(path, *, expected_image_name=None):
    """Reject the known unknown-to-free conversion instead of hiding it."""
    path, metadata, image = read_map(path)
    if expected_image_name is not None and metadata['image'] != expected_image_name:
        raise ValueError(f'{path}: 地图 image 应指向同目录的 {expected_image_name}')
    if has_unsafe_unknowns(metadata, image):
        raise ValueError(
            f'{path}: free_thresh 会把灰度 205 的未知区域当作空闲；'
            '请先备份并将 free_thresh 改为 0.196，或重新使用教程 map_saver 保存')
    return str(path)


def repair_map(path):
    """Back up and repair only canonical maps affected by the known issue."""
    path, metadata, image = read_map(path)
    if not has_unsafe_unknowns(metadata, image):
        return None
    with Image.open(image) as source:
        gray = source if source.mode == 'L' else source.convert('L')
        if any(count for level, count in enumerate(gray.histogram())
               if level not in {0, 205, 254, 255}):
            raise ValueError('混合灰度地图的语义不明确；请人工确认后修改阈值')
    backup = path.with_name(path.name + '.bak-' + datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    shutil.copy2(path, backup)
    metadata['free_thresh'] = FREE_THRESHOLD
    with NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            yaml.safe_dump(metadata, stream, sort_keys=False)
            stream.close()
            temporary.chmod(path.stat().st_mode)
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)
    return backup
