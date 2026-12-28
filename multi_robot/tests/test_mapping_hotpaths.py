import math
from pathlib import Path

import numpy as np
import pytest

from fleet_mapping import grid, registration as reg


def reference_fusion(layers, shape, resolution, origin):
    """Scalar oracle for pulling cell centres and preserving occupied splats."""
    fused = np.full(shape, -1, dtype=np.int8)
    for data, res, ox, oy, oyaw, (tx, ty, yaw) in layers:
        c, s = math.cos(yaw), math.sin(yaw)
        co, so = math.cos(oyaw), math.sin(oyaw)
        for iy, ix in np.ndindex(shape):
            wx = origin[0] + (ix + .5)*resolution - tx
            wy = origin[1] + (iy + .5)*resolution - ty
            x = c*wx + s*wy - ox
            y = -s*wx + c*wy - oy
            sx = math.floor((co*x + so*y)/res)
            sy = math.floor((-so*x + co*y)/res)
            if 0 <= sx < data.shape[1] and 0 <= sy < data.shape[0]:
                value = data[sy, sx]
                if value >= 65:
                    fused[iy, ix] = 100
                elif 0 <= value <= 25 and fused[iy, ix] != 100:
                    fused[iy, ix] = 0
        for sy, sx in np.ndindex(data.shape):
            if data[sy, sx] >= 65:
                dx, dy = (sx + .5)*res, (sy + .5)*res
                x, y = ox + co*dx - so*dy, oy + so*dx + co*dy
                ix = math.floor((tx + c*x - s*y - origin[0])/resolution)
                iy = math.floor((ty + s*x + c*y - origin[1])/resolution)
                if 0 <= ix < shape[1] and 0 <= iy < shape[0]:
                    fused[iy, ix] = 100
    return fused


def test_batched_fusion_matches_scalar_oracle_at_grid_edges(monkeypatch):
    monkeypatch.setattr(grid, '_FUSION_BATCH_CELLS', 59)
    rng = np.random.default_rng(31)
    classes = np.array([-1, 0, 25, 26, 64, 65, 100], dtype=np.int16)
    layers = [
        (rng.choice(classes, (15, 11)), .125, -1., -1., 0., (0., 0., 0.)),
        (rng.choice(classes, (13, 16))[:, ::-1], .05, -.5, -.2, .61, (.1, .3, -.32)),
        (rng.choice(classes, (6, 21)), .25, .125, 0., -.42, (-.3, .4, .57)),
    ]
    shape, resolution, origin = (23, 32), .125, (-2., -1.625)
    expected = reference_fusion(layers, shape, resolution, origin)
    np.testing.assert_array_equal(grid.fuse(layers, shape, resolution, origin), expected)


def test_dynamic_bounds_include_uncertain_cells_and_enforce_canvas_limit():
    data = np.full((7, 18), -1, dtype=np.int16)[:, ::2]
    data[1, 2] = 50
    data[4, 6] = 65
    layer = (data, .125, 2., 3., 0., (4., -4., 0.))
    empty = (np.full((20, 30), -1, dtype=np.int16), .125, 0., 0., 0., (50., 50., 0.))
    assert reg.dynamic_fusion([empty]) is None
    fused, origin = reg.dynamic_fusion([empty, layer], .125, padding=.25, max_cells=72)
    assert origin == (6., -1.125) and fused.shape == (8, 9)
    assert np.count_nonzero(fused == 100) == 1
    with pytest.raises(ValueError, match='resource limit'):
        reg.dynamic_fusion([empty, layer], .125, padding=.25, max_cells=71)


def test_occupied_subsampling_keeps_original_row_major_order():
    data = np.full((7, 13), 65, dtype=np.int16)[:, ::-1]
    data[::2, ::3] = 64
    frame = reg.Snapshot('robot1', 'boot', 1, 1, data, .05, (1., 2., .35))
    mask = data >= 65
    for edges in (False, True):
        eligible = mask & ~reg.ndimage.binary_erosion(mask) if edges else mask
        y, x = np.where(eligible)
        stride = math.ceil(len(x)/9)
        expected = frame.points(np.column_stack([x[::stride], y[::stride]]))
        np.testing.assert_array_equal(frame.occupied(limit=9, edges=edges), expected)


def test_candidate_assessments_reuse_only_their_own_map_inputs(monkeypatch):
    maps = []
    for name in ('robot1', 'robot2'):
        path = Path(__file__).parent/'data'/'restart_refinement'/f'{name}.npz'
        with np.load(path) as raw:
            maps.append(reg.Snapshot(name, str(raw['boot']), int(raw['epoch']),
                int(raw['revision']), raw['data'], float(raw['resolution']), tuple(raw['origin'])))
    pose = (4.731242930708085, .6657968585535485, .15281669630503564)
    alternative = (pose[0] + .035, *pose[1:])
    expected = [reg.assess(*maps, p) for p in (pose, alternative)]
    assert expected[0] is not None

    edt = reg.ndimage.distance_transform_edt
    calls = []

    def measured(mask):
        calls.append(mask.shape)
        return edt(mask)

    monkeypatch.setattr(reg.ndimage, 'distance_transform_edt', measured)
    a, b = map(reg._AssessmentView, maps)
    assert [reg.assess(a, b, p) for p in (pose, alternative)] == expected
    assert calls == [frame.data.shape for frame in maps]

    maps[0].data[:] = -1
    assert reg.assess(*maps, pose) is None
