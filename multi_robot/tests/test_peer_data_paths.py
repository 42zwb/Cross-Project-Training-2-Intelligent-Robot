"""Regression checks for ROS array transport and peer state lifetimes."""
from types import SimpleNamespace

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from fleet_control.peer_client import PeerClient
from fleet_control.peer_common import grid_message
from fleet_control.peer_protocol import ReplayWindow
from fleet_interfaces.msg import CoordinationEvent, MappingState, PeerState
from fleet_mapping.registration import voronoi_mask
from rclpy.serialization import deserialize_message, serialize_message
from scipy import ndimage


def test_grid_message_is_a_detached_row_major_signed_byte_copy():
    cells = np.array([[-1, 100, 0], [50, -1, 10]], np.int16).T[::-1]
    expected = cells.ravel().tolist()
    msg = grid_message(cells, .05, (-1., 2.), 'map', Time())
    cells[:] = 0
    result = deserialize_message(serialize_message(msg), type(msg))
    assert (result.info.height, result.info.width) == (3, 2)
    assert list(result.data) == expected


@pytest.mark.parametrize('margin', [.02, .35])
def test_region_mask_preserves_sorted_ties_and_clearance(margin):
    shape = (73, 113)
    seeds = {'robot3': (1., 0.), 'robot1': (-1., 0.), 'robot2': (-1., 0.)}
    yy, xx = np.indices(shape)
    x, y = -2.825+(xx+.5)*.05, -2.+(yy+.5)*.05
    old = np.argmin(np.stack([(x-p[0])**2+(y-p[1])**2
                              for _, p in sorted(seeds.items())]), axis=0)
    for index, name in enumerate(sorted(seeds)):
        expected = ndimage.distance_transform_edt(old == index)*.05 >= margin
        actual = voronoi_mask(shape, .05, (-2.825, -2.), seeds, name, margin)
        np.testing.assert_array_equal(actual, expected)


def make_client():
    client = PeerClient.__new__(PeerClient)
    client.session, client.issuer = 'test', 'user'
    client.states, client.replies, client.mappings = {}, {}, {}
    client.state_replay, client.event_replay = ReplayWindow(), ReplayWindow()
    return client


def test_peer_boot_change_discards_stale_map_and_bad_messages_do_not_retire_boot():
    client = make_client()
    name = 'robot1'
    fields = dict(robot_id=name, session_id='test', boot_id='one', map_epoch=1)
    client.state_cb(name, PeerState(**fields, sequence=1, details_json='{}'))
    for rev in (8, 7):
        client.mapping_cb(name, MappingState(**fields, revision=rev, details_json='{}'))
    fields.update(boot_id='two', map_epoch=2)
    client.state_cb(name, PeerState(**fields, sequence=10, details_json='['))
    assert client.states[name][1].boot_id == 'one'
    assert client.mappings[name][1].revision == 8
    client.state_cb(name, PeerState(**fields, sequence=1, details_json='{}'))
    assert client.states[name][1].boot_id == 'two'
    assert name not in client.mappings


def test_gateway_never_keeps_unrelated_or_finished_votes():
    client = make_client()
    name = 'robot1'
    fields = dict(robot_id=name, session_id='test', boot_id='one', sequence=1)
    client.state_cb(name, PeerState(**fields, map_epoch=1, details_json='{}'))
    vote = CoordinationEvent(**fields, phase=CoordinationEvent.MISSION_VOTE,
                             mission_id='other', payload_json='{"accepted":true}')
    client.event_cb(name, vote)
    assert not client.replies
    client.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=Time)))
    assert not client.request('command', {'command': 'pause'}, timeout=0.)['success']
    assert not client.replies
