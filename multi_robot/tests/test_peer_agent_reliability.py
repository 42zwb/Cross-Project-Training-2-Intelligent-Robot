from concurrent.futures import Future
import threading
import time
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from fleet_interfaces.msg import CoordinationEvent, MissionCommand

from fleet_control.peer_agent import PeerAgent
from fleet_control.peer_common import dumps
from fleet_control.peer_protocol import LeaseVoter, ReplayWindow
from test_peer_navigation_callbacks import agent_with_action


def test_retry_rechecks_and_can_withdraw_local_approval():
    replies = []
    agent = SimpleNamespace(session='session', name='robot1', boot='boot-a', peers={},
                            lock=threading.RLock(), last_command_order=(0, '', ''),
                            last_command=None, pending_mission=None, estop=False, local_ready=True,
                            journal=SimpleNamespace(update=lambda **fields: None),
                            emit=lambda *args, **fields: replies.append(fields['payload']['accepted']))
    agent.validate_command = PeerAgent.validate_command.__get__(agent)
    command = MissionCommand(session_id='session', command_id='mission', issuer_id='operator',
                             revision=1, kind='explore', argument='', expires_at=time.monotonic()+30,
                             participant_boot_ids=['boot-a', 'boot-b', 'boot-c'])

    PeerAgent.mission(agent, command)
    assert agent.pending_mission.command_id == command.command_id
    agent.local_ready = False
    PeerAgent.mission(agent, command)
    assert agent.pending_mission is None
    agent.local_ready = True
    PeerAgent.mission(agent, command)
    assert agent.pending_mission.command_id == command.command_id
    assert replies == [True, False, True]


def voting_agent():
    peers = {'robot2': (5., SimpleNamespace(boot_id='boot-b', aligned=True), {})}
    return SimpleNamespace(session='session', name='robot1', boot='boot-a', mission_id='mission',
                           peers=peers, lock=threading.RLock(), events_replay=ReplayWindow(),
                           mission_votes={}, voter=LeaseVoter('robot1', -10.), estop=False,
                           mapping=None)


def test_latest_vote_replaces_precommit_approval():
    agent = voting_agent()

    def vote(sequence, accepted):
        return CoordinationEvent(session_id='session', robot_id='robot2', boot_id='boot-b',
                                 sequence=sequence, phase=CoordinationEvent.MISSION_VOTE,
                                 mission_id='mission', payload_json=dumps({'accepted': accepted}))

    approved = vote(1, True)
    PeerAgent.event_cb(agent, 'robot2', approved)
    assert agent.mission_votes['mission'] == {'robot2': 'boot-b'}
    PeerAgent.event_cb(agent, 'robot2', vote(2, False))
    PeerAgent.event_cb(agent, 'robot2', approved)
    assert not agent.mission_votes['mission']
    PeerAgent.event_cb(agent, 'robot2', vote(3, True))
    assert agent.mission_votes['mission'] == {'robot2': 'boot-b'}


def test_request_checks_the_peer_from_one_freshness_snapshot():
    agent = voting_agent()
    snapshots = iter((agent.peers, {}))
    agent.live = lambda: next(snapshots)
    events = []
    agent.emit = lambda phase, **fields: events.append((phase, fields))
    request = CoordinationEvent(session_id='session', robot_id='robot2', boot_id='boot-b',
                                sequence=1, phase=CoordinationEvent.REQUEST, mission_id='mission',
                                owner_id='robot2', owner_boot='boot-b', request_id='first',
                                resource='team_motion', request_sequence=1, payload_json='{}')

    PeerAgent.event_cb(agent, 'robot2', request)
    request.sequence = 2
    request.request_sequence = 2
    PeerAgent.event_cb(agent, 'robot2', request)
    assert len(events) == 1 and events[0][0] == CoordinationEvent.GRANT
    assert agent.voter.reservations['team_motion'].sequence == 1


def test_release_is_bound_to_the_senders_boot():
    agent = voting_agent()
    assert agent.voter.grant('team_motion', 'robot2', 'old', 'old-request', 'mission', 1, 5.)
    release = CoordinationEvent(session_id='session', robot_id='robot2', boot_id='boot-b',
                                sequence=1, phase=CoordinationEvent.RELEASE, mission_id='mission',
                                owner_id='robot2', owner_boot='old', request_id='old-request',
                                stopped=True, payload_json='{}')

    PeerAgent.event_cb(agent, 'robot2', release)
    assert agent.voter.reservations['team_motion'].boot == 'old'


def cancelling_agent():
    initial, result, cancel, replacement = Future(), Future(), Future(), Future()
    agent, events = agent_with_action(initial, replacement)
    agent.mode = 'EXPLORING'
    agent.session, agent.name, agent.boot = 'session', 'robot1', 'boot-a'
    agent.auth_sequence, agent.local_ready, agent.estop, agent.mapping = 0, True, False, None
    agent.limits = lambda: {}
    agent.cfg = {'max_speed': .18}
    published = []
    agent.authpub = SimpleNamespace(publish=published.append)
    agent.request_id, agent.resource = 'old-lease', 'team_motion'
    PeerAgent.send_goal(agent)
    initial.set_result(SimpleNamespace(accepted=True, get_result_async=lambda: result,
                                       cancel_goal_async=lambda: cancel))
    agent.cancel()
    agent.mission_id, agent.request_id, agent.resource = 'new-mission', 'new-lease', 'team_motion'
    agent.work = {'target': (2., 3., 0.), 'kind': 'explore'}
    return agent, result, cancel, published, events


def test_nav2_can_reject_cancellation_as_success_result_crosses_in_flight():
    agent, result, cancel, published, events = cancelling_agent()
    replacement = agent.work
    cancel.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_REJECTED))

    PeerAgent.send_goal(agent)
    PeerAgent.publish_authorization(agent)
    assert not agent.goal_sending and not published[-1].enabled and not agent.cancel_dispatch_failed

    result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
    assert agent.work is replacement and agent.visits == [] and agent.goal_cancellation is None
    PeerAgent.send_goal(agent)
    PeerAgent.publish_authorization(agent)
    assert agent.goal_sending and published[-1].enabled
    assert [event for event, _ in events] == ['goal_sent', 'goal_sent']


def test_cancel_transport_exception_leaves_time_for_the_goal_result():
    agent, result, cancel, _, _ = cancelling_agent()
    cancel.set_exception(RuntimeError('cancel transport closed asynchronously'))
    assert agent.goal_cancellation is not None and not agent.cancel_dispatch_failed
    result.set_result(SimpleNamespace(status=GoalStatus.STATUS_ABORTED))
    assert agent.goal_cancellation is None and not agent.cancel_dispatch_failed


def test_cancel_acknowledgement_waits_for_result_unless_nav2_confirms_termination():
    waiting, result, cancel, _, _ = cancelling_agent()
    cancel.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_NONE))
    PeerAgent.send_goal(waiting)
    assert waiting.goal_cancellation is not None and not waiting.goal_sending
    result.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
    assert waiting.goal_cancellation is None

    terminated, old_result, cancel, _, _ = cancelling_agent()
    cancel.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_GOAL_TERMINATED))
    assert terminated.goal_cancellation is None
    PeerAgent.send_goal(terminated)
    replacement = terminated.work
    old_result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
    assert terminated.goal_sending and terminated.work is replacement and terminated.visits == []


def test_missing_cancel_and_result_responses_lock_out_motion_after_deadline():
    agent, result, _, published, events = cancelling_agent()
    deadline = agent.goal_cancellation.deadline
    PeerAgent._check_goal_cancellation(agent, deadline-.01)
    assert not agent.cancel_dispatch_failed
    PeerAgent._check_goal_cancellation(agent, deadline)
    assert agent.mode == 'FAULT' and agent.cancel_dispatch_failed and not agent.nav_ready
    assert ('goal_cancel_unconfirmed', {'reason': 'timeout'}) in events

    result.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
    PeerAgent.send_goal(agent)
    PeerAgent.publish_authorization(agent)
    assert agent.goal_cancellation is None and not agent.goal_sending and not published[-1].enabled


def test_formation_hold_requires_a_current_settled_report_from_every_peer():
    slots = [(0., -1.2, 0.), (0., 0., 0.), (0., 1.2, 0.)]
    plan = dict(plan_id='row', slots=slots, assignment=[0, 1, 2])
    poses = dict(zip(('robot1', 'robot2', 'robot3'), slots))
    peer = (102., SimpleNamespace(mission_id='mission'),
            dict(formation_plan_id='row', formation_settled=True))
    live = {'robot2': peer}
    events = []
    agent = SimpleNamespace(name='robot1', mode='FORMING', mission_id='mission', estop=False,
                            work=None, release_pending=None, formation_arrival=(100., 744.),
                            pose_steady_time=103., pose_sim_time=747., formation_stable=102.,
                            cfg={'robot_radius': .18}, stopped=lambda now: True,
                            team_poses=lambda: poses, live=lambda: live,
                            record=lambda event, **fields: events.append(event))

    PeerAgent.formation_finish_tick(agent, plan, 105.)
    assert agent.formation_stable is None and agent.mode == 'FORMING' and not events
    live['robot3'] = peer
    PeerAgent.formation_finish_tick(agent, plan, 106.)
    assert agent.formation_stable == 106.
    PeerAgent.formation_finish_tick(agent, plan, 109.)
    assert events == ['formation_ready']
