"""Verify compact telemetry against full snapshots, including interrupted log writes."""
import json

import pytest
from fleet_control import relative_evaluate as ev


def test_rows_remains_a_mutable_list_of_complete_records(tmp_path):
    path = tmp_path/'record.jsonl'
    path.write_bytes(b'{"extra":{"plan":[0,1]}}\r\n\t\r{"sim_time":2}\n{"sim_time":3}')
    result = ev.rows(path)
    assert isinstance(result, list) and len(result) == 2
    assert result[-1:] == [{'sim_time': 2}]
    result[0]['extra']['plan'].append(2)
    result.sort(key=lambda row: row.get('sim_time', 0))
    assert result[0]['extra']['plan'] == [0, 1, 2]
    with path.open('ab') as stream:
        stream.write(b'\n{\n')
    with pytest.raises(json.JSONDecodeError):
        ev.rows(path)


def _write_rows(path, records, unfinished=False):
    content = ''.join(json.dumps(row)+'\n' for row in records)
    path.write_text(content + ('{' if unfinished else ''), encoding='ascii')


@pytest.mark.parametrize(('log_name', 'unsafe'), [
    ('peer-observations.jsonl', False),
    ('telemetry.jsonl', False),
    ('peer-observations.jsonl', True),
])
def test_reports_are_byte_identical(tmp_path, monkeypatch, log_name, unsafe):
    run = tmp_path/'run'
    assets, maps = run/'assets', run/'results/final'
    assets.mkdir(parents=True)
    maps.mkdir(parents=True)
    names = ('robot1', 'robot2', 'robot3')
    starts = [[i*1.2, 0., 0.] for i in range(len(names))]
    steady = log_name == 'peer-observations.jsonl'
    clock = 'steady_time' if steady else 'sim_time'

    def times(t):
        return dict(sim_time=t, steady_time=100.+t) if steady else dict(sim_time=t)

    def poses(t):
        return {name: [p[0]-.04*max(0., 2.-t), p[1], p[2]]
                for name, p in zip(names, starts)}

    (run/'architecture.json').write_text('{"architecture":"decentralized"}')
    (assets/'fleet.yaml').write_text(json.dumps(dict(arena=[-5, -5, 5, 5],
        robot_radius=.18, robots=[dict(start=p) for p in starts])))
    (assets/'ground_truth.yaml').write_text(json.dumps(dict(obstacles=[['block', 0, 3, 1, 1]])))
    (maps/'frame.json').write_text('{"frame_epoch":"frame"}')
    (maps/'map.pgm').write_bytes(b'P5\n100 100\n255\n'+b'\xff'*10000)
    (maps/'shared_map.yaml').write_text(json.dumps(dict(image='map.pgm', resolution=.1,
        origin=[-5, -5, 0], free_thresh=.196, occupied_thresh=.65)))
    (run/'acceptance.json').write_bytes(b'prior-evidence')
    _write_rows(run/'resources.jsonl', [dict(rss_mb=102.)])
    for i, name in enumerate(names):
        (run/name).mkdir()
        identity = dict(robot=name, boot_id=name, map_epoch=1, mission_id='initial')
        _write_rows(run/name/'events.jsonl', [
            dict(times(1.), **identity, event='command_committed', command='explore',
                 command_id='initial'),
            dict(times(2.+i/8), **identity, event='exploration_complete'),
        ])

    telemetry = []
    modes = ('IDLE', 'EXPLORING', 'EXPLORING', 'FORMING', 'FORMING',
             'FORMING', 'FORMING', 'FORMATION_READY', 'IDLE')
    for t, mode in enumerate(modes):
        observed = max(0., t-.125)
        robots = {}
        for name, pose in poses(observed).items():
            restart = name == 'robot3' and t == 8
            robots[name] = dict(pose=pose, ready=t > 0, aligned=t > 0, frame_epoch='frame',
                mission_id='initial', boot_id='restart' if restart else name, map_epoch=2 if restart else 1,
                goal=None, trail=[pose]*12, plan=[pose]*12, safety=dict(v=.2 if unsafe else 0., w=0.),
                **{'pose_'+clock: times(observed)[clock]})
        telemetry.append(dict(times(float(t)), mode=mode, coordinate_frame='frame', team_ready=t > 0,
            region_enabled=t != 2, region_seeds=dict(zip(names, starts)),
            regions=[[-5, -5, -.5, 5], [-.5, -5, 1.8, 5], [1.8, -5, 5, 5]] if steady else [],
            formation_slots=starts if t >= 3 else [], formation_assignment=[0, 1, 2],
            robots=robots, mapping=dict(anchor_id='robot1', anchor_boot='robot1',
                                        aligned=list(names) if t > 0 else [], diagnostics=[42]*12)))
    telemetry_path, truth_path = run/log_name, run/'truth.jsonl'
    _write_rows(telemetry_path, telemetry, unfinished=True)
    _write_rows(truth_path, [dict(times(i/8), robots=poses(i/8), wall_time=500.+i)
                            for i in range(65)], unfinished=True)
    inputs_before = [p.read_bytes() for p in (telemetry_path, truth_path, run/'acceptance.json')]

    baseline_path, candidate_path = tmp_path/'baseline.json', tmp_path/'candidate.json'
    with monkeypatch.context() as patch:
        patch.setattr(ev, '_evaluation_observation', lambda item: item)
        baseline = ev.evaluate(run, output=baseline_path)
    result = ev.evaluate(run, output=candidate_path)
    assert result == baseline
    assert candidate_path.read_bytes() == baseline_path.read_bytes()
    assert [p.read_bytes() for p in (telemetry_path, truth_path, run/'acceptance.json')] == inputs_before
    assert result['association_clock'] == clock
    assert result['fixed_gauge']['observation_time'] == times(.875)[clock]
    assert result['fixed_gauge']['pose_timestamp_recorded']
    assert result['collision_evidence_pass']
    assert result['formations'][0]['actual_pass']
    assert {e['boot_id'] for e in result['alignment_history'] if e['robot'] == 'robot3'} == {'robot3', 'restart'}
    completion = result['autonomous_exploration_completion_evidence']
    if unsafe:
        assert completion is None
    else:
        assert completion['method'] == 'three_agent_durable_events'
