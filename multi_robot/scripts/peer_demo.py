#!/usr/bin/env python3
"""Peer-mode mission acceptance. No simulator truth is read during control."""
import argparse
import json
import math
from pathlib import Path
import time
from runtime_context import RuntimeClient
from fleet_control.geometry import Grid
from fleet_mapping.grid import load_map
from fleet_control.peer_protocol import MEMBERS
from peer_acceptance_readiness import ReadinessHold
from peer_acceptance_routes import formation_target, patrol_routes, patrol_release
from peer_acceptance_staging import release_clock_delay, release_state_valid, release_segment_clear


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run-dir', required=True)
    parser.add_argument('--explore-timeout', type=float, default=1200)
    parser.add_argument('--formation-timeout', type=float, default=500)
    parser.add_argument('--resume-after-exploration', action='store_true',
                        help='Development continuation only; does not establish initialization/exploration acceptance')
    args = parser.parse_args()
    run = Path(args.run_dir).resolve()
    api = RuntimeClient(run)
    log = (run/'peer-demo.jsonl').open('a', buffering=1)

    def record(event, **values):
        item = dict(event=event, wall_time=time.time(), steady_time=time.monotonic(), **values)
        log.write(json.dumps(item, ensure_ascii=False)+'\n')
        print(item, flush=True)

    def send(kind, data):
        result = api.request(kind, data, timeout=25)
        record('command', kind=kind, data=data, result=result)
        if not result['success']:
            raise RuntimeError(result['message'])
        return result

    def wait(check, seconds, context, interval=.3):
        end, last_report = time.monotonic()+seconds, 0.
        while time.monotonic() < end:
            state = api.state(timeout=.3)
            if check(state):
                return state
            failed = [n+': '+r.get('message', '本车任务失败') for n, r in state.get('robots', {}).items()
                      if r.get('mode') == 'FAULT']
            if state.get('mode') in ('FAULT', 'ESTOP') or failed:
                raise RuntimeError('；'.join(failed) if failed else state.get('message', context))
            if time.monotonic()-last_report > 15:
                record('progress', context=context, mode=state.get('mode'), ready=state.get('team_ready'),
                       robots={n: {k: r.get(k) for k in ('pose', 'travel', 'goal', 'safety')} for n, r in state['robots'].items()})
                last_report = time.monotonic()
            time.sleep(interval)
        raise TimeoutError(context+'超时')

    def saved_replicas(directory):
        send('command', {'command': 'save', 'argument': str(directory)})
        ready = ReadinessHold(MEMBERS, all_members=True)
        state = wait(lambda s: ready.update(s, time.monotonic()), 60, '保存后定位及停车确认')
        frame = json.loads((directory/'frame.json').read_text())
        if frame['frame_epoch'] != state['coordinate_frame']:
            raise RuntimeError('保存地图和当前位姿的共同坐标不一致')
        replicas = {}
        for name in MEMBERS:
            data, meta = load_map(directory/f'replica_{name}.yaml')
            replicas[name] = Grid(data, meta['resolution'], meta['origin'][:2], .18, .35)
        return state, replicas

    completed = False
    try:
        wait(lambda s: s.get('local_ready'), 180, '本车链路初始化')
        if args.resume_after_exploration:
            send('command', {'command': 'pause'})
            wait(lambda s: s.get('team_ready'), 10, '续测前共同坐标检查')
            record('development_continuation', initialization_acceptance=False,
                   exploration_acceptance=False)
        else:
            send('command', {'command': 'explore'})
            started = time.monotonic()
            wait(lambda s: s.get('team_ready'), 300, '未知起点对齐')
            record('team_initialized', seconds=time.monotonic()-started)
            # Pause/resume uses only reported control status; physical stopping is
            # checked later by the offline truth evaluator.
            wait(lambda s: min(r['travel'] for r in s['robots'].values()) >= 3, 250, '三车探索参与')
            send('command', {'command': 'pause'})
            wait(lambda s: s['mode'] == 'IDLE' and all(abs(r['safety'].get('v', 1)) < .001
                 and abs(r['safety'].get('w', 1)) < .001 for r in s['robots'].values()), 8, '暂停停车')
            send('command', {'command': 'explore'})
            wait(lambda s: s['mode'] == 'EXPLORED', max(1, args.explore_timeout-(time.monotonic()-started)), '自治探索完成')
            record('exploration_complete', seconds=time.monotonic()-started)
        state, replicas = saved_replicas(run/'results/explored')
        poses = {name: state['robots'][name]['pose'] for name in MEMBERS}
        routes = patrol_routes(replicas, poses)
        if routes is None:
            release = patrol_release(replicas, poses)
            if release is None:
                raise RuntimeError('没有同时支持三车巡逻的路线或安全退让方案')
            owner, target = release['owner'], release['target']
            frame = state['coordinate_frame']
            identities = {n: (r['boot_id'], r['map_epoch']) for n, r in state['robots'].items()}

            def guarded(value):
                at = time.monotonic()
                delay = release_clock_delay(value, release, identities, frame, at)
                if delay:
                    time.sleep(delay)
                now = time.monotonic()
                if not release_state_valid(value, release, identities, frame, now, state_elapsed=now-at):
                    raise RuntimeError('巡逻前退让的定位、车距、静止同伴或走廊失效')
                return value['robots'][owner]['mode'] == 'PATROL_COMPLETE'

            current = api.state(timeout=.3)
            guarded(current)
            robots = current['robots']
            if not release_segment_clear(replicas[owner], robots[owner]['pose'], target,
                                         [robots[n]['pose'] for n in release['others']]):
                raise RuntimeError('巡逻前退让的直线路径不再可行')
            record('patrol_release', release=release, identities=identities)
            send('command', {'command': 'patrol', 'argument': json.dumps(dict(routes={owner: [target]},
                coordinate_frame=frame, cycles=1, dwell=0, goal_timeout=120))})
            wait(guarded, 120, '巡逻前单车安全退让', interval=.05)
            send('command', {'command': 'pause'})
            ready = ReadinessHold(MEMBERS, all_members=True)
            def settled(value):
                guarded(value)
                return ready.update(value, time.monotonic())
            wait(settled, 60, '退让后停车确认', interval=.05)
            state, replicas = saved_replicas(run/'results/after-patrol-release')
            guarded(state)
            poses = {n: state['robots'][n]['pose'] for n in MEMBERS}
            if any(math.dist(poses[owner][:2], poses[n][:2]) < 1. for n in release['others']):
                raise RuntimeError('退让后车距不足')
            routes = patrol_routes(replicas, poses)
            if routes is None:
                raise RuntimeError('退让后观测地图仍不支持完整三车巡逻')
            record('patrol_release_complete', poses=poses)
        send('command', {'command': 'patrol', 'argument': json.dumps(dict(routes=routes,
            coordinate_frame=state['coordinate_frame'], cycles=1, dwell=0, goal_timeout=120))})
        wait(lambda s: s['mode'] == 'PATROL_COMPLETE', 300, '航点巡逻')
        for shape in ('triangle', 'row', 'column'):
            directory = run/'results'/f'formation-{shape}-input'
            state, replicas = saved_replicas(directory)
            poses = {name: state['robots'][name]['pose'] for name in MEMBERS}
            target = formation_target(replicas, poses, shape)
            record('formation_target', shape=shape, target=target, poses=poses, maps=str(directory))
            if target is None:
                raise RuntimeError('当前三个地图副本中没有可共同通过的'+shape+'队形路线')
            send('formation', target)
            wait(lambda s: s['mode'] == 'FORMATION_READY', args.formation_timeout, '静态队形 '+shape)
            record('formation_ready', shape=shape)
            time.sleep(1.)  # Make the ready state observable by independent recorders.
        send('command', {'command': 'estop'})
        time.sleep(1.)
        if not api.state(timeout=.2).get('estop'):
            raise RuntimeError('急停未锁定')
        send('command', {'command': 'clear-estop'})
        wait(lambda s: s['mode'] == 'IDLE' and not s['estop'], 10, '解除急停')
        send('command', {'command': 'save', 'argument': str(run/'results/final')})
        record('missions_complete')
        completed = True
    finally:
        if not completed:
            try:
                record('failure_pause', result=api.request('command', {'command': 'pause'}, timeout=8))
            except Exception as error:
                record('failure_pause_error', message=str(error))
        if api._peer:
            api._peer.close()
        log.close()


if __name__ == '__main__':
    main()
