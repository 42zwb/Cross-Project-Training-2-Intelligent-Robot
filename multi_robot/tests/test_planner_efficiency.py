import math

import numpy as np

from fleet_control.geometry import Grid, formation, plan_formation
from fleet_control.peer_auction import quote_frontiers
from fleet_control.peer_plans import validate_formation_plan
from fleet_mapping.registration import inverse, transform_points


def test_frontier_only_reconstructs_the_selected_observed_route(monkeypatch):
    data = np.full((90, 90), -1, dtype=np.int16)
    data[10:80, 10:80] = 0
    grid = Grid(data, .1, (-4.5, -4.5))
    calls = []
    reconstruct = grid.field_route

    def field_route(field, goal):
        calls.append(goal)
        return reconstruct(field, goal)

    monkeypatch.setattr(grid, 'field_route', field_route)
    result = grid.frontiers((0., 0., 0.), None)
    assert result is not None
    _, goal, route, info = result
    assert calls == [goal] and info['viewpoints'] > 1
    assert route[1][-1] == goal
    assert all(grid.data[grid.cell(point)] == 0 for point in route[1])

    calls.clear()

    def unavailable_first_route(field, candidate):
        calls.append(candidate)
        return None if candidate == goal else reconstruct(field, candidate)

    monkeypatch.setattr(grid, 'field_route', unavailable_first_route)
    fallback = grid.frontiers((0., 0., 0.), None)
    assert fallback is not None
    assert calls == [goal, fallback[1]] and math.dist(goal, fallback[1]) >= .8


def test_formation_reuses_identical_peer_blocks_and_keeps_first_optimal_order(monkeypatch):
    grid = Grid(np.zeros((80, 80), dtype=np.int16), .1, (-4., -4.))
    slots = formation('row', 0., 0., 0., 1.5)
    poses = [(-2., y, 0.) for _, y, _ in slots]
    calls = []
    search = grid.astar

    def astar(start, goal, allowed):
        calls.append((grid.cell(start), grid.cell(goal), np.packbits(allowed).tobytes()))
        return search(start, goal, allowed)

    monkeypatch.setattr(grid, 'astar', astar)
    result = plan_formation(grid, poses, slots, peer_clearance=1.)
    assert result is not None
    total, assignment, routes = result
    assert math.isclose(total, 6.) and assignment == (0, 1, 2)
    assert [owner for owner, _, _ in routes] == [0, 1, 2]
    assert all(target == slots[owner] for owner, target, _ in routes)
    assert len(calls) == len(set(calls))


def test_same_cell_frontier_quotes_preserve_exact_cost_and_unknown_barrier(monkeypatch):
    data = np.zeros((80, 80), dtype=np.int16)
    data[:, 40:44] = -1
    grid = Grid(data, .1, (-4., -4.))
    pose = (-2., -.3, 0.)
    targets = [(-1.08, .12, 0.), (-1.06, .14, 1.), (2., 0., 0.)]
    offers = {str(i): dict(frontier_id=str(i), team_target=target, visible_unknown_m2=1.)
              for i, target in enumerate(targets)}
    route = grid.astar(pose, targets[0], grid.allowed())
    assert route is not None and grid.cell(targets[0]) == grid.cell(targets[1])
    calls = []
    search = grid.astar

    def astar(start, goal, allowed, *, cost_only=False):
        calls.append(grid.cell(goal))
        assert cost_only
        return search(start, goal, allowed, cost_only=cost_only)

    monkeypatch.setattr(grid, 'astar', astar)
    costs = quote_frontiers(grid, pose, (0., 0., 0.), offers, [])
    assert costs == {'0': route[0], '1': route[0], '2': None}
    assert calls == [grid.cell(targets[0]), grid.cell(targets[2])]


def test_formation_validation_checks_between_waypoints_in_rotated_map():
    command = dict(shape='row', x=0., y=0., yaw=0., spacing=1.5)
    slots = formation('row', 0., 0., 0., 1.5)
    poses = {f'robot{i+1}': (-2., y, 0.) for i, (_, y, _) in enumerate(slots)}
    plan = dict(slots=slots, assignment=[0, 1, 2],
                routes=[(i, slot, []) for i, slot in enumerate(slots)])
    team_from_local = (1.2, -.3, .17)
    data = np.zeros((120, 120), dtype=np.int16)
    grid = Grid(data, .1, (-6., -6.))
    assert validate_formation_plan(plan, command, poses, grid, team_from_local)

    hidden = transform_points(inverse(team_from_local), [(-1., -1.5)])[0]
    blocked = data.copy()
    blocked[grid.cell(hidden)] = -1
    assert not validate_formation_plan(
        plan, command, poses, Grid(blocked, .1, (-6., -6.)), team_from_local)
