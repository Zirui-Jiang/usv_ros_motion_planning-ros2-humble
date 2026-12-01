"""ROS-message-level retry tests with a deterministic fake navigation service."""

import json
from collections import deque
from types import SimpleNamespace
import time

import pytest

pytest.importorskip("rclpy")

from builtin_interfaces.msg import Time

from usv_ladds_bridge.leg_state import LegBook
from usv_ladds_bridge.stop_task import StopExecution
from usv_ladds_bridge.route_node import RouteNode
from usv_ladds_bridge.task_feedback import make_permission
from usv_navigation_interfaces.srv import Berth, NavigateRoute, TrackTarget
from common.geodesy import GeoReference


def _leg(travel_id=53):
    point = SimpleNamespace(
        x=83.38367674866956,
        y=91.682939134985,
        speed_mps=4 * 1852 / 3600,
    )
    return SimpleNamespace(
        identity=(1000, travel_id),
        fingerprint=f"route-{travel_id}",
        travel_id=travel_id,
        x=83.38367674866956,
        y=91.682939134985,
        speed_mps=4 * 1852 / 3600,
        points=(point,),
    )


class _Now:
    @staticmethod
    def to_msg():
        return Time()


class _Clock:
    @staticmethod
    def now():
        return _Now()


class _Future:
    def __init__(self):
        self.callback = None
        self.response = None

    def add_done_callback(self, callback):
        self.callback = callback

    def result(self):
        return self.response

    def resolve(self, **values):
        self.response = SimpleNamespace(**values)
        self.callback(self)


class _Client:
    def __init__(self):
        self.requests = []
        self.futures = []
        self.ready = True

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append(request)
        future = _Future()
        self.futures.append(future)
        return future


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(json.loads(message.data))


class _Harness:
    _receive = RouteNode._receive
    _submit = RouteNode._submit
    _accepted = RouteNode._accepted
    _navigation = RouteNode._navigation
    _tick = RouteNode._tick
    _fresh_navigation_session = RouteNode._fresh_navigation_session

    def __init__(self):
        self.book = LegBook(max_timeout_retries=3)
        self.client = _Client()
        self.cancel_client = _Client()
        self.stop_client = _Client()
        self.track_client = _Client()
        self.track_target_prefix = 'b'
        self.stop_record = None
        self.stop_futures = set()
        self.stop_submitted_at = 0.0
        self.stop_retry_at = 0.0
        self.origin = GeoReference(30.5453, 114.392931)
        self.frame = "otter/map"
        self.waypoint_radius = 1.5
        self.future = None
        self.submitted_at = 0.0
        self.submitted_status_serial = 0
        self.retry_after_status_serial = 0
        self.navigation_status_serial = 1
        self.navigation_status_at = time.monotonic()
        self.navigation_session = "planner-a"
        self.retired_navigation_sessions = deque(maxlen=8)
        self.waiting_record = None
        self.navigation_status = {}
        self.cancel_future = None
        self.cancel_required = False
        self.cancel_record = None
        self.cancel_generation = 0
        self.cancel_started_at = 0.0
        self.cancel_retry_at = 0.0
        self.cancel_timed_out = False
        self.cancel_session = ''
        self.service_timeout = 0.01
        self.pending_full_route = None
        self.notices = []
        self.completions = []
        self.tx = _Publisher()
        self.progress_tx = _Publisher()
        self.topic_tx = _Publisher()
        self.vessel_pose = None
        self.vessel_pose_at = float('-inf')
        self.vessel_speed = 0.
        self.track_error_alarm_distance = 50.0
        self.command_number = 0
        self.local_path = ()
        self.hold_tx = _Publisher()
        self.holding_record = None
        self.keepout_tx = _Publisher()
        self.keepout_key = ()
        self.keepout_owner = None
        self.keepout_at = float('-inf')
        self.keepout_margin = 5.0
        self.position_hold_speed = 4.0
        self.permission = make_permission(1001, 0, 6)
        self.terminate_pending = False
        self.terminating = None
        self.terminate_reason = 'Terminated by 0235'
        self.guard_min_radius = 10.0
        self.param_client = _Client()
        self.param_reply_topic = '0093'
        self.param_queue = deque()
        self.param_pending = None
        self.param_sent = deque(maxlen=16)
        self.param_effective = None

    def __getattr__(self, name):
        method = getattr(RouteNode, name, None)
        if callable(method):
            return method.__get__(self)
        raise AttributeError(name)

    @staticmethod
    def get_clock():
        return _Clock()

    @staticmethod
    def get_logger():
        return SimpleNamespace(info=lambda text: None)

    def _notice(self, state, reason="", record=None):
        self.notices.append((state, reason, record))
        if record is not None:
            self._report_task_state(record, state)

    def _report_arrival(self, record):
        self.completions.append(record)
        RouteNode._report_arrival(self, record)

    def _warning(self, text):
        pass


def _status(session="planner-a", request_id="", state="IDLE", task_id=0, goal=None,
            waypoint_count=0, waypoint_index=0, passed_waypoints=0,
            waypoint_radius=1.5):
    return SimpleNamespace(
        data=json.dumps(
            {
                "state": state,
                "request_id": request_id,
                "task_id": task_id,
                "current_task_id": task_id,
                "goal": goal,
                "waypoint_count": waypoint_count,
                "waypoint_index": waypoint_index,
                "passed_waypoints": passed_waypoints,
                "waypoint_radius": waypoint_radius,
                "modules": {"decision": session},
            }
        )
    )


def test_timeout_retries_three_times_with_same_request_id_then_stays_unknown():
    node = _Harness()
    _, record = node.book.receive(_leg(), planner_session="planner-a")
    node._submit(record)

    for _ in range(3):
        node.submitted_at = time.monotonic() - 1.0
        node._tick()
        assert record.state == "RETRY_PENDING"
        node._navigation(_status())
        assert record.state == "SUBMITTING"

    node.submitted_at = time.monotonic() - 1.0
    node._tick()
    node._navigation(_status())

    assert len(node.client.requests) == 4
    assert {request.request_id for request in node.client.requests} == {
        record.request_id
    }
    assert record.state == "SUBMIT_UNKNOWN"
    assert "confirm navigation is cancelled" in record.reason.lower()
    assert "restart" in record.reason.lower()
    assert node.book.receive(_leg(54))[0] == "busy"


def test_new_decision_session_aborts_pending_retry_and_late_future_is_ignored():
    node = _Harness()
    _, record = node.book.receive(_leg(), planner_session="planner-a")
    node._submit(record)
    first_future = node.client.futures[0]
    node.submitted_at = time.monotonic() - 1.0
    node._tick()

    node._navigation(_status(session="planner-b"))
    first_future.resolve(
        accepted=True,
        planner_session="planner-a",
        task_id=7,
        reason="ACCEPTED",
    )

    assert len(node.client.requests) == 1
    assert record.state == "ABORTED"
    assert node.book.active is None
    assert node.completions == []


def _message(travel_id=58, speed=4, points=None, task_type=16):
    if points is None:
        points = [{'type': 1, 'longitude': 114.3938,
                   'latitude': 30.546127, 'speed': speed}]
    return SimpleNamespace(data=json.dumps({
        'travelId': travel_id, 'taskType': task_type, 'count': len(points),
        'points': points,
    }))


def _accept(node, index=-1, task_id=7):
    node.client.futures[index].resolve(
        accepted=True, planner_session='planner-a', task_id=task_id, reason='ACCEPTED')


def _multi_points():
    return [
        {'type': 1, 'longitude': 114.3938,
         'latitude': 30.546127, 'speed': 2},
        {'type': 1, 'longitude': 114.3938,
         'latitude': 30.546227, 'speed': 4},
        {'type': 1, 'longitude': 114.3938,
         'latitude': 30.546327, 'speed': 2},
    ]


def test_one_packet_submits_one_route_request_with_all_ordered_segment_speeds():
    node = _Harness()

    node._receive(_message(points=_multi_points()))

    assert len(node.client.requests) == 1
    request = node.client.requests[0]
    assert request.header.frame_id == 'otter/map'
    assert request.waypoint_radius == 1.5
    assert [(point.pose.x, point.pose.y) for point in request.waypoints] == pytest.approx([
        (83.38367674866956, 91.682939134985),
        (83.38359129340336, 102.76910894104553),
        (83.38350583759512, 113.85527891640633),
    ], abs=1e-9)
    assert [point.pose.theta for point in request.waypoints] == [0.0, 0.0, 0.0]
    assert [point.desired_speed_mps for point in request.waypoints] == pytest.approx([
        1.028888888888889, 2.057777777777778, 1.028888888888889,
    ])


def test_navigation_progress_does_not_complete_route_before_goal_reached():
    node = _Harness()
    node._receive(_message(points=_multi_points()))
    record = node.book.active
    _accept(node)

    node._navigation(_status(
        request_id=record.request_id,
        state='NAVIGATING',
        task_id=7,
        goal=[83.38350583759512, 113.85527891640633, 0.0],
        waypoint_count=3,
        waypoint_index=3,
        passed_waypoints=3,
    ))

    assert node.book.active is record
    assert record.state == 'ACTIVE'
    assert node.completions == []


def test_status_notice_uses_correlated_navigation_progress_and_current_segment():
    node = _Harness()
    node._receive(_message(points=_multi_points()))
    record = node.book.active
    _accept(node)
    node.navigation_status = json.loads(_status(
        request_id=record.request_id,
        state='NAVIGATING',
        task_id=7,
        waypoint_count=3,
        waypoint_index=1,
        passed_waypoints=1,
        waypoint_radius=1.5,
    ).data)
    node.status_pub = _Publisher()

    RouteNode._notice(node, 'ACTIVE', '', record)

    notice = node.status_pub.messages[-1]
    assert notice['waypoint_count'] == 3
    assert notice['waypoint_index'] == 1
    assert notice['current_waypoint'] == 2
    assert notice['passed_waypoints'] == 1
    assert notice['waypoint_radius'] == 1.5
    assert notice['target_x'] == pytest.approx(83.38359129340336)
    assert notice['target_y'] == pytest.approx(102.76910894104553)
    assert notice['desired_speed_mps'] == pytest.approx(2.057777777777778)


def _progress_status(record, index, state='NAVIGATING', count=3):
    return _status(request_id=record.request_id, state=state, task_id=7,
                   waypoint_count=count, waypoint_index=index, passed_waypoints=index)


def test_0053_reports_each_confirmed_waypoint_once_then_final_before_0052():
    node = _Harness()
    node._receive(_message(travel_id=61, points=_multi_points()))
    record = node.book.active
    _accept(node)

    for index in (0, 0, 1, 1, 2):
        node._navigation(_progress_status(record, index))
    assert node.progress_tx.messages == [
        {'travelId': 61, 'taskIndex': 0},
        {'travelId': 61, 'taskIndex': 1},
        {'travelId': 61, 'taskIndex': 2},
    ]
    assert node.tx.messages == []

    node._navigation(_progress_status(record, 3, state='GOAL_REACHED'))
    assert node.progress_tx.messages[-1] == {'travelId': 61, 'taskIndex': 3}
    assert node.tx.messages == [{'travelId': 61, 'taskFinish': 1}]


def test_0053_ignores_status_of_another_request_or_waypoint_count():
    node = _Harness()
    node._receive(_message(points=_multi_points()))
    record = node.book.active
    _accept(node)

    node._navigation(_status(request_id='gui-goal', state='NAVIGATING', task_id=6,
                             waypoint_count=3, waypoint_index=1))
    node._navigation(_progress_status(record, 1, count=2))
    assert node.progress_tx.messages == []


def test_0053_is_not_sent_for_aborted_route():
    node = _Harness()
    node._receive(_message(points=_multi_points()))
    record = node.book.active
    _accept(node)
    node._navigation(_progress_status(record, 1))
    node._navigation(_progress_status(record, 2, state='CANCELLED'))
    assert record.state == 'ABORTED'
    assert node.progress_tx.messages == [{'travelId': 58, 'taskIndex': 1}]


def test_0053_guard_route_reports_final_index_once_with_guard_0052():
    node = _Harness()
    content = json.loads(_message(travel_id=62, points=_multi_points()).data)
    content.update(taskType=80)
    node._receive(SimpleNamespace(data=json.dumps(content)))
    record = node.book.active
    _accept(node)
    node._navigation(_progress_status(record, 2))
    for _ in range(2):
        node._navigation(_progress_status(record, 3, state='GUARDING'))
    assert node.progress_tx.messages == [
        {'travelId': 62, 'taskIndex': 2},
        {'travelId': 62, 'taskIndex': 3},
    ]
    assert node.tx.messages == [{'travelId': 62, 'taskType': 80, 'taskFinish': 2}]


# 0211 值守类型交给决策：1 绕圆、2 随漂带上半径（太小抬到 guard_min_radius，没给填 0 用决策默认值）和回位航速，
# 不带值守艏向；没带值守类型时仍是定点保持。
@pytest.mark.parametrize('changes, mode, radius, warned', [
    (dict(guardingType=1, guardingRadius=30.0, guardingHeading=90), NavigateRoute.Request.GUARD_ORBIT, 30.0, True),
    (dict(guardingType=2, guardingRadius=3.0), NavigateRoute.Request.GUARD_DRIFT, 10.0, True),
    (dict(guardingType=2), NavigateRoute.Request.GUARD_DRIFT, 0.0, False),
    (dict(guardingHeading=90), NavigateRoute.Request.GUARD_HOLD, 0.0, False),
])
def test_guard_type_is_passed_to_the_route_request(changes, mode, radius, warned):
    node = _Harness()
    content = json.loads(_message(travel_id=63, points=_multi_points()).data)
    content.update(taskType=80, **changes)
    node._receive(SimpleNamespace(data=json.dumps(content)))
    request = node.client.requests[-1]
    assert request.guard_on_arrival and request.guard_mode == mode
    assert request.guard_radius == pytest.approx(radius)
    if mode == NavigateRoute.Request.GUARD_HOLD:
        assert request.guard_speed_mps == 0.0 and request.guard_heading_enabled
    else:
        assert request.guard_speed_mps == pytest.approx(4.0 * 1852.0 / 3600.0)
        assert not request.guard_heading_enabled
    assert any(state == 'UNAPPLIED_CONSTRAINT' for state, _, _ in node.notices) == warned


def test_receiving_same_route_after_completion_starts_new_execution():
    node = _Harness()
    node._receive(_message())
    first = node.book.active
    _accept(node)
    node._navigation(_status(request_id=first.request_id, state='GOAL_REACHED', task_id=7))
    node._receive(_message())

    assert len(node.client.requests) == 2
    assert node.client.requests[1].request_id != first.request_id
    assert node.client.requests[1].waypoints[0].desired_speed_mps == pytest.approx(
        2.0577777778)
    assert node.completions == [first]


def test_active_route_is_cancelled_before_same_route_restarts():
    node = _Harness()
    node._receive(_message())
    first = node.book.active
    _accept(node)
    node._receive(_message(speed=2))

    assert len(node.cancel_client.requests) == 1
    assert len(node.client.requests) == 1
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')

    assert first.state == 'ABORTED'
    assert len(node.client.requests) == 2
    assert node.client.requests[1].request_id != first.request_id
    assert node.client.requests[1].waypoints[0].desired_speed_mps == pytest.approx(
        1.0288888889)


def test_cancelled_status_does_not_bypass_zero_output_acknowledgement():
    node = _Harness()
    node._receive(_message())
    first = node.book.active
    _accept(node)
    node._receive(_message())
    node._navigation(_status(request_id=first.request_id, state='CANCELLED', task_id=7))
    assert len(node.client.requests) == 1
    node.cancel_client.futures[0].resolve(success=False, message='zero-output timeout')
    node._tick()
    assert len(node.client.requests) == 1
    node.cancel_retry_at = 0.0
    node._tick()
    node.cancel_client.futures[-1].resolve(success=True, message='zero thrust active')
    assert len(node.client.requests) == 2


def test_new_route_during_unconfirmed_submission_waits_for_acceptance_before_cancel():
    node = _Harness()
    node._receive(_message())
    node._receive(_message(speed=2))
    assert node.cancel_client.requests == []
    assert len(node.client.requests) == 1
    _accept(node)
    assert len(node.cancel_client.requests) == 1
    assert len(node.client.requests) == 1
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    assert len(node.client.requests) == 2


def test_latest_waiting_route_replaces_previous_and_superseded_completion_is_suppressed():
    node = _Harness()
    node._receive(_message())
    first = node.book.active
    _accept(node)
    node._receive(_message(speed=2))
    waiting = node.waiting_record
    node._receive(_message(speed=3))
    node._navigation(_status(request_id=first.request_id, state='GOAL_REACHED', task_id=7))
    assert node.completions == []
    assert waiting.state == 'ABORTED'
    assert len(node.cancel_client.requests) == 1
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    assert len(node.client.requests) == 2
    assert node.client.requests[-1].waypoints[0].desired_speed_mps == pytest.approx(
        1.5433333333)


def test_single_received_route_waiting_for_navigation_starts_when_ready_without_resend():
    node = _Harness()
    node.client.ready = False
    node._receive(_message())
    assert node.client.requests == []
    node.client.ready = True
    node._navigation(_status())
    assert len(node.client.requests) == 1


def test_gui_navigation_is_cancelled_before_received_route_starts():
    node = _Harness()
    node._navigation(_status(state='ACTIVE', goal=[3, 4, 0], task_id=8))
    node._receive(_message())
    assert len(node.cancel_client.requests) == 1
    assert node.client.requests == []
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    assert len(node.client.requests) == 1


def test_invalid_packet_does_not_interrupt_existing_navigation():
    node = _Harness()
    node._receive(_message())
    first = node.book.active
    _accept(node)
    node._receive(SimpleNamespace(data='{"travelId":58,"count":3}'))
    assert node.book.active is first
    assert node.cancel_client.requests == []
    assert node.notices[-1][0] == 'INVALID_TASK'


def test_cancel_timeout_keeps_same_future_and_waits_for_late_success():
    node = _Harness()
    node._receive(_message())
    _accept(node)
    node._receive(_message())
    future = node.cancel_client.futures[0]
    node.cancel_started_at = time.monotonic() - 1.0
    node._tick()
    node._tick()
    assert len(node.cancel_client.requests) == 1
    assert len(node.client.requests) == 1
    assert any(state == 'CANCEL_UNKNOWN' for state, _, _ in node.notices)
    future.resolve(success=True, message='zero thrust active')
    assert len(node.client.requests) == 2


def test_old_cancel_and_accept_callbacks_do_not_affect_new_session_execution():
    node = _Harness()
    node._receive(_message())
    old_future = node.client.futures[0]
    _accept(node)
    node._receive(_message())
    cancel_future = node.cancel_client.futures[0]
    node._navigation(_status(session='planner-b'))
    current = node.book.active
    notice_count = len(node.notices)
    cancel_future.resolve(success=True, message='old cancellation')
    old_future.resolve(accepted=True, planner_session='planner-a', task_id=7, reason='ACCEPTED')
    assert node.book.active is current
    assert current.planner_session == 'planner-b'
    assert len(node.client.requests) == 2
    assert len(node.notices) == notice_count


def test_unknown_old_submission_cannot_be_bypassed_until_matching_status_arrives():
    node = _Harness()
    node._receive(_message())
    old = node.book.active
    node._receive(_message(speed=2))
    for _ in range(4):
        node.submitted_at = time.monotonic() - 1.0
        node._tick()
        node._navigation(_status())
    assert old.state == 'SUBMIT_UNKNOWN'
    assert len(node.client.requests) == 4
    assert node.cancel_client.requests == []
    node._navigation(_status(request_id=old.request_id, state='ACTIVE', task_id=7, goal=[83, 92, 0]))
    assert len(node.cancel_client.requests) == 1
    assert len(node.client.requests) == 4
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    assert len(node.client.requests) == 5
    assert node.client.requests[-1].request_id != old.request_id


def test_busy_due_to_gui_race_cancels_then_retries_same_received_execution():
    node = _Harness()
    node._receive(_message())
    request_id = node.client.requests[0].request_id
    node.client.futures[0].resolve(
        accepted=False, planner_session='planner-a', task_id=0, reason='BUSY: GUI goal active')
    assert len(node.cancel_client.requests) == 1
    assert len(node.client.requests) == 1
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    assert len(node.client.requests) == 2
    assert node.client.requests[-1].request_id == request_id


def test_newer_packet_is_preserved_when_older_submission_returns_busy():
    node = _Harness()
    node._receive(_message(speed=4))
    first_id = node.client.requests[0].request_id
    node._receive(_message(speed=2))
    node.client.futures[0].resolve(
        accepted=False, planner_session='planner-a', task_id=0, reason='BUSY: GUI goal active')
    assert len(node.cancel_client.requests) == 1
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    assert len(node.client.requests) == 2
    assert node.client.requests[-1].request_id != first_id
    assert node.client.requests[-1].waypoints[0].desired_speed_mps == pytest.approx(
        1.0288888889)


def test_new_session_service_acceptance_before_status_preserves_completion_association():
    node = _Harness()
    node._receive(_message())
    record = node.book.active
    node.client.futures[0].resolve(
        accepted=True, planner_session='planner-b', task_id=2, reason='ACCEPTED')

    assert node.book.active is record
    assert record.planner_session == 'planner-b'
    assert node.navigation_session == 'planner-b'
    assert node._fresh_navigation_session() == ''
    node._navigation(_status(session='planner-a'))
    assert node.book.active is record
    assert node.navigation_session == 'planner-b'
    node._navigation(_status(session='planner-b', request_id=record.request_id,
                             state='GOAL_REACHED', task_id=2))
    assert node.completions == [record]


def test_response_from_retired_session_does_not_rebind_current_request():
    node = _Harness()
    node._navigation(_status(session='planner-b'))
    node._receive(_message())
    record = node.book.active
    node.client.futures[0].resolve(
        accepted=True, planner_session='planner-a', task_id=9, reason='ACCEPTED')
    assert node.book.active is record
    assert record.planner_session == 'planner-b'
    assert record.task_id == -1
    assert record.state == 'SUBMITTING'
    node._navigation(_status(session='planner-a', request_id=record.request_id,
                             state='GOAL_REACHED', task_id=9))
    assert node.completions == []
    assert node.navigation_session == 'planner-b'


def test_guard_arrival_sends_0052_once_without_ending_micro_control():
    node = _Harness()
    content = json.loads(_message(points=_multi_points()).data)
    content.update(taskType=80, guardingHeading=0)
    node._receive(SimpleNamespace(data=json.dumps(content)))
    request = node.client.requests[-1]
    assert request.guard_on_arrival is True
    assert request.guard_heading_enabled is True
    assert request.guard_heading == pytest.approx(1.5707963267948966)
    record = node.book.active
    _accept(node)
    node._navigation(_status(request_id=record.request_id, state='GUARDING', task_id=7))
    assert record.state == 'GUARDING'
    assert node.book.active is record
    assert node.completions == [record]
    assert node.tx.messages == [{
        'travelId': record.leg.travel_id, 'taskType': 80, 'taskFinish': 2,
    }]
    assert node.notices[-1][0] == 'GUARDING'
    for state in ('GUARDING', 'GUARD_BLOCKED', 'GUARDING'):
        node._navigation(_status(request_id=record.request_id, state=state, task_id=7))
    assert node.completions == [record]
    assert len(node.tx.messages) == 1
    assert node.book.active is record
    # A new route must still cancel the ongoing guard, despite the arrival ACK.
    node._receive(_message(travel_id=59))
    assert len(node.cancel_client.requests) == 1
    assert len(node.client.requests) == 1


def test_guard_arrival_during_replacement_is_not_reported_as_new_route_arrival():
    node = _Harness()
    content = json.loads(_message().data)
    content.update(taskType=80, guardingHeading=None)
    node._receive(SimpleNamespace(data=json.dumps(content)))
    record = node.book.active
    _accept(node)
    node._receive(_message(travel_id=59))
    node._navigation(_status(request_id=record.request_id, state='GUARDING', task_id=7))
    assert node.tx.messages == []
    assert record.state == 'ABORTED'
    assert len(node.client.requests) == 1
    node.cancel_client.futures[0].resolve(success=True, message='CANCELLED')
    assert len(node.client.requests) == 2


def test_stop_does_not_wait_for_pending_route_acceptance_or_fresh_status():
    node = _Harness()
    node._receive(_message())
    record = node.book.active
    old_future = node.client.futures[0]
    node._receive(_message(speed=2))
    waiting = node.waiting_record
    node.navigation_status_at = float('-inf')
    node._receive_stop(SimpleNamespace(data='{}'))
    assert len(node.stop_client.requests) == 1
    assert record.request_id in node.stop_client.requests[0].superseded_request_ids
    assert record.state == waiting.state == 'ABORTED'
    assert node.waiting_record is None
    assert node.book.active is None
    old_future.resolve(accepted=True, planner_session='planner-a', task_id=7, reason='ACCEPTED')
    assert node.book.active is None
    assert node.completions == []


def test_stop_accepted_does_not_mean_stopped_and_new_route_waits_for_matching_status():
    node = _Harness()
    node._receive_stop(SimpleNamespace(data='{}'))
    stop = node.stop_record
    node._receive(_message())
    node.stop_client.futures[0].resolve(accepted=True, planner_session='planner-a', task_id=8, reason='STOPPING')
    assert node.client.requests == []
    node._navigation(_status(request_id='old-stop', state='STOPPED', task_id=7))
    assert node.client.requests == []
    node._navigation(_status(request_id=stop.request_id, state='STOPPED', task_id=8))
    assert len(node.client.requests) == 1
    assert node.completions == []


def test_stop_timeout_retries_same_id_but_old_unresolved_stop_still_blocks_new_route():
    node = _Harness()
    node._receive_stop(SimpleNamespace(data='{}'))
    stop = node.stop_record
    node.stop_submitted_at = time.monotonic() - 1
    node._tick()
    assert len(node.stop_client.requests) == 2
    assert {r.request_id for r in node.stop_client.requests} == {stop.request_id}
    node.stop_client.futures[-1].resolve(accepted=True, planner_session='planner-a', task_id=8, reason='STOPPING')
    node._navigation(_status(request_id=stop.request_id, state='STOPPED', task_id=8))
    node._receive(_message())
    assert node.client.requests == []
    node.stop_client.futures[0].resolve(accepted=True, planner_session='planner-a', task_id=8, reason='STOPPING')
    assert len(node.client.requests) == 1


def test_stop_during_cancel_waits_for_old_cancel_result_before_new_route():
    node = _Harness()
    node._receive(_message())
    _accept(node)
    node._receive(_message(speed=2))
    cancel_future = node.cancel_client.futures[0]
    node._receive_stop(SimpleNamespace(data='{}'))
    stop = node.stop_record
    node.stop_client.futures[0].resolve(accepted=True, planner_session='planner-a', task_id=8, reason='STOPPING')
    node._navigation(_status(request_id=stop.request_id, state='STOPPED', task_id=8))
    node._receive(_message(speed=3))
    assert len(node.client.requests) == 1
    cancel_future.resolve(success=False, message='Active braking cannot be cancelled')
    assert len(node.client.requests) == 2


def test_berthing_arrival_sends_0052_with_task_finish_4():
    node = _Harness()
    node._receive_berth(_message(task_type=4))
    record = node.book.active
    assert len(record.leg.points) == 1
    assert record.leg.protocol == '0212'
    assert record.leg.task_type == 4
    _accept(node)
    node._navigation(_status(request_id=record.request_id, state='GOAL_REACHED', task_id=7))
    assert node.completions == [record]
    assert node.tx.messages == [{
        'travelId': record.leg.travel_id, 'taskType': 4, 'taskFinish': 4,
    }]


def test_berth_progress_does_not_send_0053():
    # 0053 属于 0211 航路；0212 靠离泊只回 0052。
    node = _Harness()
    node._receive_berth(_message(task_type=4))
    record = node.book.active
    _accept(node)
    node._navigation(_progress_status(record, 0, count=1))
    node._navigation(_progress_status(record, 1, state='GOAL_REACHED', count=1))
    assert node.completions == [record]
    assert node.progress_tx.messages == []


def test_route_arrival_still_sends_task_finish_1():
    node = _Harness()
    node._receive(_message())
    record = node.book.active
    _accept(node)
    node._navigation(_status(request_id=record.request_id, state='GOAL_REACHED', task_id=7))
    assert node.tx.messages == [{'travelId': record.leg.travel_id, 'taskFinish': 1}]


def test_berth_replaces_active_route_before_submitting():
    node = _Harness()
    node._receive(_message())
    first = node.book.active
    _accept(node)
    node._receive_berth(_message(travel_id=59, speed=2, task_type=3))
    assert first.state == 'ACTIVE'
    assert len(node.cancel_client.requests) == 1
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    assert first.state == 'ABORTED'
    assert '0212' in first.reason
    assert len(node.client.requests) == 2
    assert node.book.active.request_id != first.request_id
    assert node.book.active.leg.protocol == '0212'
    assert node.client.requests[-1].waypoints[0].desired_speed_mps == pytest.approx(
        1.0288888889)


# ---- 带泊位中心和泊位艏向的 0212：提交到靠离泊服务 ----

def _vector_berth_message(task_type=4, travel_id=61):
    return SimpleNamespace(data=json.dumps({'content': {
        'travelId': travel_id, 'taskType': task_type, 'berthSpeed': 2,
        'outBerthLat': 30.5461, 'outBerthLon': 114.3938,
        'berthCenterLat': 30.54618, 'berthCenterLon': 114.3938, 'berthHeading': 90,
    }, 'head': {'sendPlatform': 1000}}))


def _berth_harness():
    node = _Harness()
    node.berth_client = _Client()
    return node


def test_vector_berth_goes_to_the_berth_service_and_reports_0052_on_completion():
    node = _berth_harness()
    node._receive_berth(_vector_berth_message())
    record = node.book.active
    assert node.client.requests == [] and len(node.berth_client.requests) == 1
    request = node.berth_client.requests[0]
    assert request.operation == Berth.Request.BERTH
    assert request.request_id == record.request_id and request.header.frame_id == 'otter/map'
    berth = node.origin.to_local(30.54618, 114.3938)
    approach = node.origin.to_local(30.5461, 114.3938)
    assert (request.berth.x, request.berth.y) == pytest.approx(berth[:2])
    assert request.berth.theta == pytest.approx(0.0)
    assert (request.approach.x, request.approach.y) == pytest.approx(approach[:2])
    assert request.desired_speed_mps == pytest.approx(2 * 1852 / 3600)
    node.berth_client.futures[0].resolve(
        accepted=True, planner_session='planner-a', task_id=7, reason='ACCEPTED')
    assert record.state == 'ACTIVE'
    # 航渡和平移阶段都只是进行中；决策在平移阶段换了内部任务号，对外任务号不变。
    node._navigation(_status(request_id=record.request_id, state='NAVIGATING', task_id=7))
    node._navigation(SimpleNamespace(data=json.dumps({
        'state': 'TRANSLATING', 'request_id': record.request_id, 'task_id': 7, 'current_task_id': 8,
        'goal': [1.0, 2.0, 0.0], 'modules': {'decision': 'planner-a'}})))
    assert node.completions == [] and node.book.active is record
    node._navigation(SimpleNamespace(data=json.dumps({
        'state': 'GOAL_REACHED', 'request_id': record.request_id, 'task_id': 7, 'current_task_id': 9,
        'goal': None, 'modules': {'decision': 'planner-a'}})))
    assert node.completions == [record]
    assert node.tx.messages == [{'travelId': 61, 'taskType': 4, 'taskFinish': 4}]
    assert node.progress_tx.messages == []


def test_vector_unberth_request_carries_no_transit_speed():
    node = _berth_harness()
    # 离泊请求的 theta 是到离泊点后要转到的艏向，取 berthHeading（90 即正东，yaw 0），与船的当前艏向（这里朝北）无关。
    berth = node.origin.to_local(30.54618, 114.3938)
    node.vessel_pose, node.vessel_pose_at = (berth[0], berth[1], 1.5707963), time.monotonic()
    node._receive_berth(_vector_berth_message(task_type=3))
    request = node.berth_client.requests[0]
    assert request.operation == Berth.Request.UNBERTH and request.desired_speed_mps == 0.0
    assert request.berth.theta == pytest.approx(0.0)
    record = node.book.active
    node.berth_client.futures[0].resolve(
        accepted=True, planner_session='planner-a', task_id=7, reason='ACCEPTED')
    node._navigation(_status(request_id=record.request_id, state='GOAL_REACHED', task_id=7))
    assert node.tx.messages == [{'travelId': 61, 'taskType': 3, 'taskFinish': 3}]


# 平移前检查不通过时决策报 BERTH_FAILED：执行中止，不回 0052，0234 报异常结束。
def test_berth_failure_aborts_without_completion_feedback():
    node = _berth_harness()
    node._receive_berth(_vector_berth_message())
    record = node.book.active
    node.berth_client.futures[0].resolve(
        accepted=True, planner_session='planner-a', task_id=7, reason='ACCEPTED')
    node._navigation(_status(request_id=record.request_id, state='BERTH_FAILED', task_id=7))
    assert record.state == 'ABORTED' and node.book.active is None
    assert node.completions == [] and node.tx.messages == []
    assert _sent(node, '0234')[-1]['taskState'] == 3 and _sent(node, '0234')[-1]['errorInfo'] == '靠离泊失败'


# 靠离泊服务没起来时保留这次执行，服务就绪后不用重发报文；航路服务是否就绪与它无关。
def test_vector_berth_waits_for_the_berth_service():
    node = _berth_harness()
    node.berth_client.ready = False
    node._receive_berth(_vector_berth_message())
    assert node.berth_client.requests == [] and node.client.requests == []
    assert node.waiting_record is not None
    assert node.notices[-1][0] == 'WAITING_NAVIGATION'
    node.berth_client.ready = True
    node.client.ready = False
    node._tick()
    assert len(node.berth_client.requests) == 1 and node.waiting_record is None


# 拒收（例如船模没有横向力）不改走航路服务。
def test_rejected_vector_berth_is_not_downgraded_to_a_route():
    node = _berth_harness()
    node._receive_berth(_vector_berth_message())
    record = node.book.active
    node.berth_client.futures[0].resolve(
        accepted=False, planner_session='planner-a', task_id=0,
        reason='Vector translation requires a vessel that can produce lateral force')
    assert record.state == 'REJECTED' and node.book.active is None
    assert node.client.requests == [] and node.tx.messages == []


# 通用发送通道上某个主题的业务对象，按发出顺序。
def _sent(node, topic):
    return [message['content'] for message in node.topic_tx.messages if message['topic'] == topic]


# 0332 刹停中的 0234（1123 版任务类型 40 紧急停船，执行中）。
STOP_RUNNING = {'taskState': 1, 'taskType': 40, 'taskPointIndex': 0, 'trackErrorAlarm': 0, 'isAvoidingObstacle': 0,
                'errorInfo': ''}


# 决策受理时回 0001 接收、0236 和第一包 0234；0001、0236 只发一次，到达后再发一包结束的 0234。0236 的 taskType 回 0211 下发的 16。
def test_acceptance_reports_receipt_feedback_and_execution_once():
    node = _Harness()
    node.vessel_pose, node.vessel_pose_at = (0.0, 0.0, 0.0), time.monotonic()
    node._receive(_message(travel_id=61, points=_multi_points()))
    record = node.book.active
    assert node.topic_tx.messages == []
    _accept(node)
    assert _sent(node, '0001') == [{'state': 1}]
    feedback = _sent(node, '0236')
    assert len(feedback) == 1 and feedback[0]['taskType'] == 16 and feedback[0]['cmdNum'] == 0
    assert feedback[0]['taskState'] == 1 and feedback[0]['platform'] == 1001
    assert feedback[0]['totalCount'] == feedback[0]['pathTrackCount'] == 3
    assert [point['id'] for point in feedback[0]['pathTrackPoints']] == [1, 2, 3]
    assert _sent(node, '0234') == [{'taskState': 1, 'taskType': 16, 'taskPointIndex': 0,
                                    'trackErrorAlarm': 0, 'isAvoidingObstacle': 0, 'errorInfo': ''}]
    assert record.start_position == (0.0, 0.0)
    node._navigation(_progress_status(record, 1))
    assert len(_sent(node, '0001')) == 1 and len(_sent(node, '0236')) == 1
    node._navigation(_progress_status(record, 3, state='GOAL_REACHED'))
    assert _sent(node, '0234')[-1]['taskState'] == 2
    assert len(_sent(node, '0001')) == 1
    # 到达后清航线：一包 taskState 2、不带点的 0236，一包不带点、完成度 100 的 0237。
    cleared = _sent(node, '0236')[-1]
    assert len(_sent(node, '0236')) == 2 and cleared['taskState'] == 2 and cleared['pathTrackPoints'] == []
    assert _sent(node, '0237')[-1]['points'] == [] and _sent(node, '0237')[-1]['totalProgress'] == 100


# 1110 版 0234 的任务类型：0211 原样报 taskType，0212 统一报 63 抵泊 / 64 离泊 / 65 靠泊（旧编码也换算），0331 报 48 动力定位。
@pytest.mark.parametrize('protocol, task_type, expected', [
    ('0211', 16, 16), ('0211', 17, 17), ('0211', 20, 20), ('0211', 80, 80),
    ('0212', 63, 63), ('0212', 64, 64), ('0212', 65, 65), ('0212', 2, 65), ('0212', 4, 65), ('0212', 1, 64),
    ('0212', 3, 64),
    ('0331', 80, 48)])
def test_execution_task_type_uses_protocol_1110_codes(protocol, task_type, expected):
    record = SimpleNamespace(leg=SimpleNamespace(protocol=protocol, task_type=task_type))
    assert _Harness()._execution_type(record) == expected


# 0211 带 taskId 时，0001、0236、0234、0053、0052 都原样带回。
def test_task_id_is_echoed_in_route_feedback():
    node = _Harness()
    node.vessel_pose, node.vessel_pose_at = (0.0, 0.0, 0.0), time.monotonic()
    root = json.loads(_message(travel_id=66, points=_multi_points()).data)
    root.get('content', root)['taskId'] = 7001
    node._receive(SimpleNamespace(data=json.dumps(root)))
    record = node.book.active
    _accept(node)
    assert _sent(node, '0001') == [{'state': 1, 'taskId': 7001}]
    assert _sent(node, '0236')[0]['taskId'] == 7001 and _sent(node, '0234')[0]['taskId'] == 7001
    node._navigation(_progress_status(record, 3, state='GOAL_REACHED'))
    assert _sent(node, '0234')[-1]['taskId'] == 7001
    assert node.progress_tx.messages[-1]['taskId'] == 7001 and node.tx.messages[-1]['taskId'] == 7001


# 报文无效、决策拒绝都回 0001 拒绝，不发 0236、0234。
def test_invalid_or_rejected_route_reports_refusal():
    node = _Harness()
    node._receive(SimpleNamespace(data='{"taskType":16}'))
    assert _sent(node, '0001') == [{'state': 0}]
    node._receive(_message())
    node.client.futures[0].resolve(accepted=False, planner_session='planner-a', task_id=-1, reason='no path')
    assert _sent(node, '0001') == [{'state': 0}, {'state': 0}]
    assert _sent(node, '0236') == [] and _sent(node, '0234') == []


# 决策忙（与界面目标抢占）的拒绝还会重试，这时不回拒绝，受理后才回接收。
def test_busy_rejection_is_not_a_refusal():
    node = _Harness()
    node._receive(_message())
    node.client.futures[0].resolve(accepted=False, planner_session='planner-a', task_id=-1, reason='BUSY')
    assert _sent(node, '0001') == []


# 排队中被新航线顶替的回拒绝；开始过的任务被 0332 打断时发结束的 0234。
def test_superseded_and_stopped_routes():
    node = _Harness()
    node.client.ready = False
    node._receive(_message(travel_id=1))
    node._receive(_message(travel_id=2))
    assert _sent(node, '0001') == [{'state': 0}]
    node.client.ready = True
    node._advance()
    record = node.book.active
    _accept(node)
    assert _sent(node, '0001') == [{'state': 0}, {'state': 1}]
    node._receive_stop(SimpleNamespace(data='{}'))
    # 被打断任务结束的那包在前，随后是紧急停船（任务类型 40）执行中的那包。
    assert record.state == 'ABORTED' and _sent(node, '0234')[-2]['taskState'] == 2
    assert _sent(node, '0234')[-1] == STOP_RUNNING


def _task_reports(node):
    return [message for message in node.topic_tx.messages if message['topic'] not in ('0612', '0012')]


# 0612 推进设备权限状态、0012 平台状态不管有没有任务都每秒发一条：执行平台 1001、无人、自主；
# 没有新鲜船位时转速按航速 0 估算为 600。
def test_permission_is_reported_every_second_without_a_task():
    node = _Harness()
    node._report_second()
    node.vessel_speed = 10 * 1852.0 / 3600.0
    node.vessel_pose, node.vessel_pose_at = (0.0, 0.0, 0.0), time.monotonic()
    node._report_second()
    assert _sent(node, '0612') == [{'platform': 1001, 'driveMode': 0, 'currentPermission': 6}] * 2
    assert [status['propellerRPM1'] for status in _sent(node, '0012')] == [600, 855]
    assert _task_reports(node) == [] and node.progress_tx.messages == []


# 每秒上报：0053 当前航点、0234、0237；还没受理时不发，结束后不发。
def test_second_reports_while_active():
    node = _Harness()
    node._receive(_message(travel_id=61, points=_multi_points()))
    record = node.book.active
    node._report_second()
    assert node.progress_tx.messages == [] and _task_reports(node) == []
    _accept(node)
    node.vessel_pose, node.vessel_pose_at = (0.0, 0.0, 0.0), time.monotonic()
    node.local_path = ((0.0, 0.0), (40.0, 40.0), (83.0, 91.0))
    node._navigation(_progress_status(record, 1))
    before = len(node.progress_tx.messages)
    node._report_second()
    assert node.progress_tx.messages[before:] == [{'travelId': 61, 'taskIndex': 1}]
    assert _sent(node, '0234')[-1]['taskPointIndex'] == 1
    execution = _sent(node, '0237')[-1]
    # 0211 报文头没带 recvPlatform 时，0237 的执行平台填本侧 1001。
    assert execution['platform'] == 1001
    assert execution['currentLeg'] == 1 and execution['count'] == 3
    assert [point['type'] for point in execution['points']] == [0, 1, 6]
    assert execution['totalRemainVoyage'] >= execution['remainVoyage'] > 0
    node._navigation(_progress_status(record, 3, state='GOAL_REACHED'))
    before = (len(node.progress_tx.messages), len(_task_reports(node)))
    node._report_second()
    assert (len(node.progress_tx.messages), len(_task_reports(node))) == before


# 航迹误差过大才报警；避碰机动时船有意离开航线，不报。
def test_track_error_alarm_is_suppressed_while_avoiding():
    node = _Harness()
    node._receive(_message(travel_id=61, points=_multi_points()))
    record = node.book.active
    _accept(node)
    node.vessel_pose, node.vessel_pose_at = (0.0, 0.0, 0.0), time.monotonic()
    record.start_position = (0.0, 0.0)
    node._navigation(_progress_status(record, 1))
    node.vessel_pose = (400.0, 95.0, 0.0)
    node._report_second()
    assert _sent(node, '0234')[-1]['trackErrorAlarm'] == 1
    status = json.loads(_progress_status(record, 1).data)
    status['avoidance'] = {'active': True}
    node._navigation(SimpleNamespace(data=json.dumps(status)))
    node._report_second()
    assert _sent(node, '0234')[-1]['trackErrorAlarm'] == 0
    assert _sent(node, '0234')[-1]['isAvoidingObstacle'] == 1


# 0331 定点位控的报文：期望经纬度在地图 (100, 50)，艏向 90 度。
def _hold_message(heading=90.0, **fields):
    latitude, longitude, _ = GeoReference(30.5453, 114.392931).to_geographic(100.0, 50.0)
    content = dict(taskId=3, cmdNum=7, platform=1000, longitude=longitude, latitude=latitude, heading=heading, **fields)
    return SimpleNamespace(data=json.dumps({'head': {'sendPlatform': 1001}, 'content': content}))


# 受理后发 0236（阵位保持）和 0234（类型 6），不发 0001；到点不发 0052，继续发 0234；新航线顶替时发结束的 0234 并撤销目标。
def test_position_hold_reports_until_replaced():
    node = _Harness()
    node._receive_position_hold(_hold_message())
    record = node.book.active
    assert record.leg.protocol == '0331' and record.leg.travel_id == 3
    request = node.client.requests[-1]
    assert len(request.waypoints) == 1
    assert request.waypoints[0].pose.x == pytest.approx(100.0, abs=0.01)
    assert request.waypoints[0].desired_speed_mps == pytest.approx(4.0 * 1852.0 / 3600.0)
    _accept(node)
    assert _sent(node, '0001') == []
    feedback = _sent(node, '0236')
    assert len(feedback) == 1 and feedback[0]['taskType'] == 48
    assert (feedback[0]['cmdNum'], feedback[0]['platform'], feedback[0]['expectedHeading']) == (7, 1000, 90.0)
    assert _sent(node, '0234') == [{'taskState': 1, 'taskType': 48, 'taskPointIndex': 0,
                                    'trackErrorAlarm': 0, 'isAvoidingObstacle': 0, 'errorInfo': '', 'taskId': 3}]
    assert feedback[0]['taskId'] == 3
    assert node.hold_tx.messages[-1]['heading'] == 90.0
    assert node.hold_tx.messages[-1]['x'] == pytest.approx(100.0, abs=0.01)
    node._navigation(_status(request_id=record.request_id, state='GUARDING', task_id=7,
                             waypoint_count=1, waypoint_index=1))
    assert node.tx.messages == [] and node.holding_record is record
    assert all(item['taskState'] == 1 for item in _sent(node, '0234'))
    before = len(_sent(node, '0234'))
    node._report_second()
    assert len(_sent(node, '0234')) == before + 1 and _sent(node, '0234')[-1]['taskState'] == 1
    assert node.progress_tx.messages == [] and _sent(node, '0237') == []
    node._receive(_message())
    assert _sent(node, '0234')[-1]['taskState'] == 2 and node.hold_tx.messages[-1] == {}
    assert node.holding_record is None


# 0332 打断正在保持的 0331。
def test_stop_ends_position_hold():
    node = _Harness()
    node._receive_position_hold(_hold_message(heading=361))
    record = node.book.active
    _accept(node)
    assert record.leg.hold_heading is None and _sent(node, '0236')[0]['expectedHeading'] == 361
    node._navigation(_status(request_id=record.request_id, state='GUARDING', task_id=7,
                             waypoint_count=1, waypoint_index=1))
    node._receive_stop(SimpleNamespace(data='{}'))
    assert node.holding_record is None and _sent(node, '0234')[-2]['taskState'] == 2
    assert _sent(node, '0234')[-1] == STOP_RUNNING
    assert node.hold_tx.messages[-1] == {} and len(node.stop_client.requests) == 1


# 还没到点就被顶替：同样撤销目标。
def test_position_hold_replaced_before_arrival():
    node = _Harness()
    node._receive_position_hold(_hold_message())
    _accept(node)
    node._receive_stop(SimpleNamespace(data='{}'))
    assert _sent(node, '0234')[-2]['taskState'] == 2 and node.hold_tx.messages[-1] == {}


# 无效的 0331 不打断正在执行的任务，也不再当刹车。
@pytest.mark.parametrize('data', ['{}', '{"content":{}}', '[]', ''])
def test_invalid_position_hold_does_not_touch_the_current_task(data):
    node = _Harness()
    node._receive(_message())
    record = node.book.active
    node._receive_position_hold(SimpleNamespace(data=data))
    assert node.book.active is record and node.stop_client.requests == [] and len(node.client.requests) == 1


# 主目录用决策的值守模式保持：到点转入值守，艏向为真北 90 度即地图 yaw 0。
def test_position_hold_uses_guard_on_arrival():
    node = _Harness()
    node._receive_position_hold(_hold_message())
    request = node.client.requests[-1]
    assert request.guard_on_arrival and request.guard_heading_enabled
    assert request.guard_heading == pytest.approx(0.0)


# 带禁航区的航线：先把禁航区发给接收节点，等它进代价地图（KEEPOUT_SETTLE 秒）再提交；结束时撤销。
def _keepout_message(box):
    origin = GeoReference(30.5453, 114.392931)
    polygon = []
    for x, y in box:
        latitude, longitude, _ = origin.to_geographic(x, y)
        polygon.append({'areaLongitude': longitude, 'areaLatitude': latitude})
    body = json.loads(_message().data)
    content = body['content'] if 'content' in body else body
    content.update(areasCount=1, areas=[{'funcId': 0, 'polygonCount': len(polygon), 'polygon': polygon}])
    return SimpleNamespace(data=json.dumps(body))


BOX = ((0.0, 0.0), (40.0, 0.0), (40.0, 40.0), (0.0, 40.0))


def test_keepouts_are_published_before_the_route_is_submitted():
    node = _Harness()
    node._receive(_keepout_message(BOX))
    polygons = node.keepout_tx.messages[-1]['polygons']
    assert len(polygons) == 1 and polygons[0][1][0] == pytest.approx(40.0, abs=0.01)
    assert node.keepout_tx.messages[-1]['margin'] == 5.0
    assert node.client.requests == [] and node.notices[-1][0] == 'WAITING_KEEPOUT'
    node.keepout_at -= 5.0
    node._tick()
    assert len(node.client.requests) == 1
    record = node.book.active
    _accept(node)
    node._navigation(_status(request_id=record.request_id, state='GOAL_REACHED', task_id=7,
                             waypoint_count=1, waypoint_index=1))
    assert node.keepout_tx.messages[-1] == {'polygons': [], 'margin': 5.0}


# 船已经在禁航区里：拒收，回 0001 拒绝，不发禁航区。
def test_vessel_inside_a_keepout_is_refused():
    node = _Harness()
    node.vessel_pose, node.vessel_pose_at = (20.0, 20.0, 0.0), time.monotonic()
    node._receive(_keepout_message(BOX))
    assert node.book.active is None and node.client.requests == [] and node.keepout_tx.messages == []
    assert _sent(node, '0001') == [{'state': 0}] and node.notices[-1][0] == 'INVALID_TASK'


# 新航线不带禁航区：旧的禁航区随即撤销，新航线不用等。
def test_new_route_without_keepouts_clears_the_old_ones():
    node = _Harness()
    node._receive(_keepout_message(BOX))
    node.keepout_at -= 5.0
    node._tick()
    _accept(node)
    node._receive(_message())
    assert node.keepout_tx.messages[-1] == {'polygons': [], 'margin': 5.0}


# 航点离禁航区不到外扩距离：拒收，回 0001 拒绝。
def test_waypoint_within_the_margin_is_refused():
    node = _Harness()
    leg = json.loads(_message().data)
    content = leg['content'] if 'content' in leg else leg
    point = content['points'][0]
    x, y, _ = GeoReference(30.5453, 114.392931).to_local(point['latitude'], point['longitude'])
    box = ((x + 2.0, y - 10.0), (x + 20.0, y - 10.0), (x + 20.0, y + 10.0), (x + 2.0, y + 10.0))
    node._receive(_keepout_message(box))
    assert node.book.active is None and _sent(node, '0001') == [{'state': 0}]
    assert 'within 5 m of keep-out area 0' in node.notices[-1][1]


# 当前航段穿过禁航区：绕开它而偏离航线时不报航迹误差。
def test_no_track_alarm_while_detouring_around_a_keepout():
    node = _Harness()
    leg = json.loads(_message().data)
    content = leg['content'] if 'content' in leg else leg
    point = content['points'][0]
    x, y, _ = GeoReference(30.5453, 114.392931).to_local(point['latitude'], point['longitude'])
    box = ((0.4 * x - 5, 0.4 * y - 5), (0.4 * x + 5, 0.4 * y - 5), (0.4 * x + 5, 0.4 * y + 5), (0.4 * x - 5, 0.4 * y + 5))
    node._receive(_keepout_message(box))
    node.keepout_at -= 5.0
    node._tick()
    record = node.book.active
    _accept(node)
    record.start_position = (0.0, 0.0)
    node.vessel_pose, node.vessel_pose_at = (0.4 * x + 80.0, 0.4 * y - 80.0, 0.0), time.monotonic()
    node._report_second()
    assert _sent(node, '0234')[-1]['trackErrorAlarm'] == 0


# 0235 任务终止/继续（1111 版）的报文。
def _terminate_message(terminate=1):
    return SimpleNamespace(data=json.dumps({'head': {'sendPlatform': 1000}, 'content': {
        'platform': 1001, 'taskTerminate': terminate}}))


# 0235 终止正在执行的航线：取消导航（零推力，不刹车），确认后发结束的 0234 和 taskState 2 的 0236，不发 0052。
def test_terminate_cancels_the_running_route_and_reports_it_ended():
    node = _Harness()
    node._receive(_message(travel_id=61, points=_multi_points()))
    record = node.book.active
    _accept(node)
    assert [item['taskState'] for item in _sent(node, '0236')] == [1]
    node._receive_terminate(_terminate_message())
    assert len(node.cancel_client.requests) == 1 and node.stop_client.requests == []
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    assert node.book.active is None
    assert (record.state, record.reason) == ('ABORTED', 'Terminated by 0235')
    assert _sent(node, '0234')[-1]['taskState'] == 2
    feedback = _sent(node, '0236')
    assert [item['taskState'] for item in feedback] == [1, 2]
    # 结束的那包不带路径点，另发一包不带点的 0237：前端据此清掉全局、局部航线。
    assert feedback[-1]['pathTrackCount'] == 0 and feedback[-1]['pathTrackPoints'] == []
    assert _sent(node, '0237')[-1]['count'] == 0 and _sent(node, '0237')[-1]['points'] == []
    assert node.tx.messages == [] and node.terminating is None


# 决策还没受理就收到终止：等受理（有了任务号）再取消，免得迟到的受理把任务顶回来。
def test_terminate_before_acceptance_waits_for_the_task_id():
    node = _Harness()
    node._receive(_message(travel_id=62))
    node._receive_terminate(_terminate_message())
    assert node.terminate_pending and node.cancel_client.requests == []
    _accept(node)
    node._tick()
    assert len(node.cancel_client.requests) == 1 and not node.terminate_pending


# 还在排队、没开始执行的任务直接作废；后面再来的新任务照常执行。
def test_terminate_drops_a_queued_route_and_a_later_route_still_runs():
    node = _Harness()
    node.client.ready = False
    node._receive(_message(travel_id=63))
    queued = node.waiting_record
    node._receive_terminate(_terminate_message())
    assert node.waiting_record is None and queued.state == 'ABORTED'
    assert node.cancel_client.requests == [] and _sent(node, '0001') == [{'state': 0}]
    node.client.ready = True
    node._receive(_message(travel_id=64))
    assert node.book.active is not None and node.book.active.leg.travel_id == 64


# 0235 任务继续：不动当前任务，发一次 taskState 1 的 0236；没有任务时什么都不发、不取消。
def test_continue_resends_the_running_feedback_and_terminate_without_a_task_is_a_no_op():
    node = _Harness()
    node._receive_terminate(_terminate_message())
    node._receive_terminate(_terminate_message(0))
    assert node.cancel_client.requests == [] and _sent(node, '0236') == []
    assert [state for state, _, _ in node.notices[-2:]] == ['TASK_TERMINATE', 'TASK_CONTINUE']
    node._receive(_message(travel_id=65, points=_multi_points()))
    record = node.book.active
    _accept(node)
    node._receive_terminate(_terminate_message(0))
    assert node.book.active is record and node.cancel_client.requests == []
    assert [item['taskState'] for item in _sent(node, '0236')] == [1, 1]


# 新 0211 还在排队（旧任务未取消、新任务未受理）时收到 0235 继续：不拿旧任务回 0236，新任务受理时那包（taskType 20）就是回复。
def test_continue_while_a_newer_route_is_queued_waits_for_its_acceptance():
    node = _Harness()
    node._receive(_message(travel_id=20, points=_multi_points(), task_type=16))
    _accept(node)
    node._receive(_message(travel_id=21, task_type=20, points=[
        {'type': 1, 'longitude': 114.3938, 'latitude': 30.546127, 'speed': 0, 'time': 90}]))
    assert node.waiting_record is not None and node.book.active.leg.task_type == 16
    node._receive_terminate(_terminate_message(0))
    node._receive_terminate(_terminate_message(0))
    assert [item['taskType'] for item in _sent(node, '0236')] == [16]
    assert node.notices[-1][0] == 'TASK_CONTINUE'
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    node._tick()
    _accept(node, task_id=8)
    feedback = _sent(node, '0236')
    # 时间航渡的 0236 是轨迹跟踪形式；提交给决策的航点带到达耗时、航速为 0。
    assert [item['taskType'] for item in feedback] == [16, 20] and feedback[-1]['trajectoryTrackCount'] == 1
    assert feedback[-1]['trajectoryTrackPoints'][0]['arriveTime'] == 90 and 'pathTrackPoints' not in feedback[-1]
    waypoint = node.client.requests[-1].waypoints[0]
    assert waypoint.arrival_time_s == 90. and waypoint.desired_speed_mps == 0.
    node._receive_terminate(_terminate_message(0))
    again = _sent(node, '0236')
    assert [item['taskType'] for item in again] == [16, 20, 20]
    # 任务继续时再发的那包，开始时间不变。
    assert again[-1]['trajectoryTrackTime'] == again[-2]['trajectoryTrackTime']


# 0331 定点位控也能终止：保持目标撤销，发结束的 0234 和阵位保持形式、taskState 2 的 0236。
def test_terminate_ends_a_position_hold():
    node = _Harness()
    node._receive_position_hold(_hold_message())
    record = node.book.active
    _accept(node)
    node._navigation(_status(request_id=record.request_id, state='GUARDING', task_id=7,
                             waypoint_count=1, waypoint_index=1))
    node._receive_terminate(_terminate_message())
    assert node.hold_tx.messages[-1] == {} and _sent(node, '0234')[-1]['taskState'] == 2
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    feedback = _sent(node, '0236')
    assert [(item['taskType'], item['taskState']) for item in feedback] == [(48, 1), (48, 2)]
    assert record.reason == 'Terminated by 0235'


@pytest.mark.parametrize('content', [{'taskTerminate': 2}, {'taskTerminate': '1'}, {}, {'taskTerminate': True}])
def test_invalid_terminate_is_dropped(content):
    node = _Harness()
    node._receive(_message(travel_id=66))
    _accept(node)
    node._receive_terminate(SimpleNamespace(data=json.dumps({'content': content})))
    assert node.notices[-1][0] == 'INVALID_TASK' and node.cancel_client.requests == []


# 0221 目标跟踪的报文：批号 7，目标正后方 50 米，跟 600 秒。
def _track_message(**fields):
    content = dict(taskType=32, batch=7, targetFrom=1, maintainDistance=50, relativeDirect=180, trackTime=600)
    content.update(fields)
    return SimpleNamespace(data=json.dumps({'head': {'sendPlatform': 1001, 'recvPlatform': 1001}, 'content': content}))


def _accept_track(node, task_id=7):
    node.track_client.futures[-1].resolve(
        accepted=True, planner_session='planner-a', task_id=task_id, reason='ACCEPTED')


# 0221 提交到目标跟踪服务：批号加前缀成目标编号，距离方位换成前、左偏移。受理后发 0001、目标跟踪形式的 0236 和 0234（类型 32）；
# 执行中每秒发 0234 和 0238（局部路径），不发 0053、0237；时长用完（GOAL_REACHED）发结束的 0234、0236 和空的 0238，不发 0052。
def test_track_task_reports_until_its_duration_ends():
    node = _Harness()
    node._receive_track(_track_message(taskId=41))
    record = node.book.active
    assert record.leg.protocol == '0221' and node.client.requests == []
    request = node.track_client.requests[-1]
    assert request.target_id == 'b7' and request.duration_s == 600.0 and request.max_speed_mps == 0.0
    assert request.offset_forward == pytest.approx(-50.0) and request.offset_left == pytest.approx(0.0, abs=1e-9)
    assert request.offset_frame == TrackTarget.Request.FRAME_TARGET
    _accept_track(node)
    assert _sent(node, '0001') == [{'state': 1, 'taskId': 41}]
    assert _sent(node, '0236') == [{'taskState': 1, 'cmdNum': 0, 'platform': 1001, 'taskType': 32, 'batch': 7,
                                    'maintainDistance': 50.0, 'relativeDirect': 180.0, 'taskId': 41}]
    assert _sent(node, '0234') == [{'taskState': 1, 'taskType': 32, 'taskPointIndex': 0,
                                    'trackErrorAlarm': 0, 'isAvoidingObstacle': 0, 'errorInfo': '', 'taskId': 41}]
    node._navigation(_status(request_id=record.request_id, state='TRACKING', task_id=7, waypoint_count=1))
    assert record.state == 'ACTIVE'
    node.local_path = ((0.0, 0.0), (10.0, 0.0), (20.0, 5.0))
    node._report_second()
    assert len(_sent(node, '0234')) == 2 and _sent(node, '0234')[-1]['taskState'] == 1
    path = _sent(node, '0238')
    assert len(path) == 1 and path[0]['count'] == 3 and path[0]['platform'] == 1001 and path[0]['taskId'] == 41
    assert node.progress_tx.messages == [] and _sent(node, '0237') == []
    node._navigation(_status(request_id=record.request_id, state='GOAL_REACHED', task_id=7, waypoint_count=1))
    assert record.state == 'COMPLETED' and node.tx.messages == []
    assert _sent(node, '0234')[-1]['taskState'] == 2
    assert [(item['taskType'], item['taskState']) for item in _sent(node, '0236')] == [(32, 1), (32, 2)]
    assert _sent(node, '0238')[-1]['count'] == 0


# 目标丢失（决策报 TARGET_LOST）：任务中途结束，发异常结束的 0234、结束的 0236，原因里带上决策的说明。
def test_track_task_ends_when_the_target_is_lost():
    node = _Harness()
    node._receive_track(_track_message())
    record = node.book.active
    _accept_track(node)
    status = json.loads(_status(request_id=record.request_id, state='TARGET_LOST', task_id=7, waypoint_count=1).data)
    status['reason'] = 'Target b7 has not been reported for 11 s'
    node._navigation(SimpleNamespace(data=json.dumps(status)))
    assert record.state == 'ABORTED' and record.reason.startswith('TARGET_LOST: Target b7')
    assert node.book.active is None and node.tx.messages == []
    # 目标丢失是异常结束：0234 报 taskState 3，errorInfo 带决策的说明；0236 仍是 2（结束）。
    finished = _sent(node, '0234')[-1]
    assert finished['taskState'] == 3 and finished['errorInfo'] == '跟踪目标丢失：Target b7 has not been reported for 11 s'
    assert _sent(node, '0236')[-1]['taskState'] == 2


# 决策拒绝（目标不在列表里、距离太近）：回 0001 拒绝，不发 0236、0234。
def test_track_task_rejected_by_decision_reports_refusal():
    node = _Harness()
    node._receive_track(_track_message())
    record = node.book.active
    node.track_client.futures[-1].resolve(
        accepted=False, planner_session='planner-a', task_id=0,
        reason='Target b7 is not in the current target list (known: none)')
    assert record.state == 'REJECTED' and node.book.active is None
    assert _sent(node, '0001') == [{'state': 0}]
    assert _sent(node, '0236') == [] and _sent(node, '0234') == []


# 无效的 0221 回 0001 拒绝，不打断正在执行的任务。
@pytest.mark.parametrize('fields', [dict(taskType=16), dict(batch=None), dict(maintainDistance=0),
                                    dict(relativeDirect=400)])
def test_invalid_track_message_is_refused_without_touching_the_current_task(fields):
    node = _Harness()
    node._receive(_message(travel_id=66))
    _accept(node)
    active = node.book.active
    node._receive_track(_track_message(**fields))
    assert node.book.active is active and node.waiting_record is None
    assert node.notices[-1][0] == 'INVALID_TASK' and node.track_client.requests == []
    assert _sent(node, '0001')[-1] == {'state': 0}


# 0235 终止目标跟踪：取消导航，确认后发结束的 0234、一包 taskState 2 的 0236（不重复）和空的 0238。
def test_terminate_ends_a_track_task():
    node = _Harness()
    node._receive_track(_track_message())
    record = node.book.active
    _accept_track(node)
    node._navigation(_status(request_id=record.request_id, state='TRACKING', task_id=7, waypoint_count=1))
    node._receive_terminate(_terminate_message())
    assert len(node.cancel_client.requests) == 1
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    assert record.state == 'ABORTED' and record.reason == 'Terminated by 0235'
    assert [(item['taskType'], item['taskState']) for item in _sent(node, '0236')] == [(32, 1), (32, 2)]
    assert _sent(node, '0234')[-1]['taskState'] == 2 and _sent(node, '0238')[-1]['count'] == 0


# 跟踪中来了新的 0211：先取消跟踪再提交航线；不替旧任务发结束的 0236（新任务受理的那包顶替），0238 清空。
def test_route_replaces_a_running_track_task():
    node = _Harness()
    node._receive_track(_track_message())
    record = node.book.active
    _accept_track(node)
    node._navigation(_status(request_id=record.request_id, state='TRACKING', task_id=7, waypoint_count=1,
                             goal=[1.0, 2.0, 0.0]))
    node._receive(_message(travel_id=67))
    assert len(node.cancel_client.requests) == 1 and node.client.requests == []
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    assert record.state == 'ABORTED' and len(node.client.requests) == 1
    assert [item['taskState'] for item in _sent(node, '0236')] == [1]
    assert _sent(node, '0234')[-1]['taskState'] == 2 and _sent(node, '0238')[-1]['count'] == 0
    assert node.book.active.leg.travel_id == 67


# 0221 带禁航区时，占位点不当航点去核对禁航区（它在地图原点，不是要去的地方）。
def test_track_placeholder_point_is_not_checked_against_keepouts():
    origin = GeoReference(30.5453, 114.392931)
    polygon = []
    for x, y in ((-50, -50), (50, -50), (50, 50), (-50, 50)):
        latitude, longitude, _ = origin.to_geographic(x, y)
        polygon.append(dict(areaLongitude=longitude, areaLatitude=latitude))
    node = _Harness()
    node.vessel_pose, node.vessel_pose_at = (500.0, 500.0, 0.0), time.monotonic()
    node._receive_track(_track_message(areasCount=1, areas=[dict(funcId=4, polygonCount=4, polygon=polygon)]))
    assert node.waiting_record is not None or node.book.active is not None
    assert all(notice[0] != 'INVALID_TASK' for notice in node.notices)


# ---- 0234 覆盖所有任务、异常结束报 taskState 3 + errorInfo（前端 2026-11-23 清单） ----

def _timed_message():
    return _message(travel_id=21, task_type=20, points=[
        {'type': 1, 'longitude': 114.3938, 'latitude': 30.546127, 'speed': 0, 'time': 90}])


# 各种任务都发 0234：受理时一包、执行中每秒一包、到达后一包结束（taskState 2，errorInfo 为空）。
# 0211 的 0 修改航路原样报 0；0212 走航路服务和走靠离泊服务的都报 65 靠泊。
@pytest.mark.parametrize('kind, expected', [
    ('route-modify', 0), ('route-timed', 20), ('route-patrol', 18), ('berth-route', 65), ('berth-vector', 65)])
def test_every_task_kind_reports_0234(kind, expected):
    node = _berth_harness()
    if kind == 'route-modify':
        node._receive(_message(task_type=0))
    elif kind == 'route-timed':
        node._receive(_timed_message())
    elif kind == 'route-patrol':
        node._receive(_message(task_type=18))
    elif kind == 'berth-route':
        node._receive_berth(_message(task_type=4))
    else:
        node._receive_berth(_vector_berth_message())
    record = node.book.active
    client = node.berth_client if kind == 'berth-vector' else node.client
    client.futures[-1].resolve(accepted=True, planner_session='planner-a', task_id=7, reason='ACCEPTED')
    assert [(item['taskState'], item['taskType']) for item in _sent(node, '0234')] == [(1, expected)]
    node._navigation(_status(request_id=record.request_id, state='NAVIGATING', task_id=7, waypoint_count=1))
    node._report_second()
    assert [(item['taskState'], item['taskType']) for item in _sent(node, '0234')] == [(1, expected)] * 2
    node._navigation(_status(request_id=record.request_id, state='GOAL_REACHED', task_id=7, waypoint_count=1))
    assert record.state == 'COMPLETED'
    assert _sent(node, '0234')[-1] == {'taskState': 2, 'taskType': expected, 'taskPointIndex': 0,
                                       'trackErrorAlarm': 0, 'isAvoidingObstacle': 0, 'errorInfo': ''}


# 0211 定点值守（80）：到点转入值守后照常每秒发 0234（类型 80），被新任务替换时发结束的那包。
def test_guard_route_keeps_reporting_0234_until_replaced():
    node = _Harness()
    node._receive(_message(task_type=80))
    record = node.book.active
    _accept(node)
    node._navigation(_status(request_id=record.request_id, state='GUARDING', task_id=7,
                             waypoint_count=1, waypoint_index=1))
    assert record.state == 'GUARDING'
    node._report_second()
    assert [(item['taskState'], item['taskType']) for item in _sent(node, '0234')] == [(1, 80), (1, 80)]
    node._receive(_message(travel_id=59))
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    assert _sent(node, '0234')[-1]['taskState'] == 2 and _sent(node, '0234')[-1]['errorInfo'] == ''


# 航控或感知重启（决策报 MODULE_RESTART）：任务异常结束，0234 报 3，errorInfo 带中文说明和决策的细节。
def test_module_restart_reports_abnormal_end():
    node = _Harness()
    node._receive(_message(travel_id=61, points=_multi_points()))
    record = node.book.active
    _accept(node)
    status = json.loads(_progress_status(record, 1, state='MODULE_RESTART').data)
    status['reason'] = 'control restarted; submit a new goal'
    node._navigation(SimpleNamespace(data=json.dumps(status)))
    assert record.state == 'ABORTED' and node.book.active is None
    finished = _sent(node, '0234')[-1]
    assert finished['taskState'] == 3 and finished['taskPointIndex'] == 1
    assert finished['errorInfo'] == '感知或航控模块重启，任务中断：control restarted; submit a new goal'
    assert len([item for item in _sent(node, '0234') if item['taskState'] != 1]) == 1


# 决策的 CANCELLED：本适配器为替换任务发起的取消算正常结束（2）；别的来源（界面、其他客户端）取消的算异常结束（3）。
def test_cancelled_is_abnormal_only_when_someone_else_cancelled():
    node = _Harness()
    node._receive(_message())
    first = node.book.active
    _accept(node)
    node._receive(_message(travel_id=59))
    node._navigation(_status(request_id=first.request_id, state='CANCELLED', task_id=7))
    assert first.state == 'ABORTED'
    assert (_sent(node, '0234')[-1]['taskState'], _sent(node, '0234')[-1]['errorInfo']) == (2, '')

    node = _Harness()
    node._receive(_message())
    record = node.book.active
    _accept(node)
    node._navigation(_status(request_id=record.request_id, state='CANCELLED', task_id=7))
    assert (_sent(node, '0234')[-1]['taskState'], _sent(node, '0234')[-1]['errorInfo']) == (3, '导航被其他来源取消')


# 被界面或其他客户端的新目标顶掉（决策状态换成别的请求）：异常结束。
def test_navigation_replaced_by_another_source_reports_abnormal_end():
    node = _Harness()
    node._receive(_message())
    record = node.book.active
    _accept(node)
    node._navigation(_status(request_id='gui-goal', state='NAVIGATING', task_id=8))
    assert record.state == 'ABORTED'
    assert _sent(node, '0234')[-1]['taskState'] == 3
    assert _sent(node, '0234')[-1]['errorInfo'] == '导航目标被其他来源替换，任务中断'


# 0331 保持中决策重启：发异常结束的 0234 并撤销保持目标；之后决策状态再报会话变化也不重复发。
def test_decision_restart_ends_position_hold_abnormally():
    node = _Harness()
    node._receive_position_hold(_hold_message())
    record = node.book.active
    _accept(node)
    node._navigation(_status(request_id=record.request_id, state='GUARDING', task_id=7,
                             waypoint_count=1, waypoint_index=1))
    assert node.holding_record is record
    node._navigation(_status(session='planner-b'))
    ended = [item for item in _sent(node, '0234') if item['taskState'] != 1]
    assert ended == [{'taskState': 3, 'taskType': 48, 'taskPointIndex': 0, 'trackErrorAlarm': 0,
                      'isAvoidingObstacle': 0, 'errorInfo': '决策模块重启，任务中断', 'taskId': 3}]
    assert node.holding_record is None and node.hold_tx.messages[-1] == {}


# ---- 0211 航路修改（taskType 0，前端 2026-11-23 清单）：下发的仍是全局航线，只有还没到的点变了 ----

def _route_points(*east):
    """四个由南往北的点；east 给出各点的经度增量（0.002 度约 190 米），改了的点往东挪。"""
    east = east + (0.0,) * (4 - len(east))
    return [{'type': 1, 'longitude': 114.3938 + offset, 'latitude': 30.546127 + 0.0001 * index, 'speed': 4}
            for index, offset in enumerate(east)]


def _route_status(record, index, count, task_id, state='NAVIGATING'):
    return _status(request_id=record.request_id, state=state, task_id=task_id,
                   waypoint_count=count, waypoint_index=index, passed_waypoints=index)


# 原航线走过两个点后收到修改：只把没走过的两个点交给决策；0053、0234、0237 的航点序号接着原航线数，
# 0236 带全部航点；修改后的第一段从受理时的船位连到第一个没走过的点，船偏离已走过的点不算航迹误差。
def test_route_modify_continues_from_the_first_unvisited_point():
    node = _Harness()
    node._receive(_message(travel_id=70, points=_route_points()))
    base = node.book.active
    _accept(node)
    for index in (0, 1, 2):
        node._navigation(_route_status(base, index, 4, 7))
    node._receive(_message(travel_id=70, task_type=0, points=_route_points(0.0, 0.0, 0.002, 0.002)))
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    modify = node.book.active
    assert modify is not base and modify.first_index == 2
    request = node.client.requests[-1]
    expected = [(point.x, point.y) for point in modify.leg.points[2:]]
    assert [(point.pose.x, point.pose.y) for point in request.waypoints] == pytest.approx(expected)
    assert expected[0][0] > 150.0
    node.vessel_pose, node.vessel_pose_at = (0.0, 300.0, 0.0), time.monotonic()
    _accept(node, task_id=8)
    assert _sent(node, '0001')[-1] == {'state': 1}
    feedback = _sent(node, '0236')[-1]
    assert feedback['taskType'] == 0 and feedback['pathTrackCount'] == 4
    assert (_sent(node, '0234')[-1]['taskType'], _sent(node, '0234')[-1]['taskPointIndex']) == (0, 2)
    progress = len(node.progress_tx.messages)
    node._navigation(_route_status(modify, 0, 2, 8))
    node._report_second()
    assert node.progress_tx.messages[progress:] == [{'travelId': 70, 'taskIndex': 2}] * 2
    execution = _sent(node, '0234')[-1]
    assert (execution['taskPointIndex'], execution['trackErrorAlarm']) == (2, 0)
    assert _sent(node, '0237')[-1]['currentLeg'] == 2
    node._navigation(_route_status(modify, 1, 2, 8))
    node._navigation(_route_status(modify, 2, 2, 8, state='GOAL_REACHED'))
    assert node.progress_tx.messages[-2:] == [{'travelId': 70, 'taskIndex': 3}, {'travelId': 70, 'taskIndex': 4}]
    assert node.tx.messages == [{'travelId': 70, 'taskFinish': 1}]
    assert _sent(node, '0234')[-1]['taskState'] == 2


# 修改再修改：已走过的点数接着上一次修改数；已走过的点被改了就从那个点重新走，并告警。
def test_route_modify_of_a_modified_route_and_of_a_visited_point():
    node = _Harness()
    node._receive(_message(travel_id=71, points=_route_points()))
    base = node.book.active
    _accept(node)
    node._navigation(_route_status(base, 2, 4, 7))
    node._receive(_message(travel_id=71, task_type=0, points=_route_points(0.0, 0.0, 0.002, 0.002)))
    node.cancel_client.futures[-1].resolve(success=True, message='zero thrust active')
    first = node.book.active
    _accept(node, task_id=8)
    node._navigation(_route_status(first, 1, 2, 8))
    node._receive(_message(travel_id=71, task_type=0, points=_route_points(0.0, 0.0, 0.002, 0.004)))
    node.cancel_client.futures[-1].resolve(success=True, message='zero thrust active')
    second = node.book.active
    assert second.first_index == 3 and len(node.client.requests[-1].waypoints) == 1
    _accept(node, task_id=9)
    node._navigation(_route_status(second, 0, 1, 9))
    node._receive(_message(travel_id=71, task_type=0, points=_route_points(0.0, 0.001, 0.002, 0.004)))
    node.cancel_client.futures[-1].resolve(success=True, message='zero thrust active')
    third = node.book.active
    assert third.first_index == 1 and len(node.client.requests[-1].waypoints) == 3
    assert any(state == 'UNAPPLIED_CONSTRAINT' and '第 2 个航点' in reason for state, reason, _ in node.notices)


# 没有可改的航线（空闲，或在执行的不是 0211）时从第一个点走；值守中的航线点都走过了，只开往最后一个点。
def test_route_modify_without_a_route_to_modify_and_after_every_point_was_visited():
    node = _Harness()
    node._receive(_message(travel_id=72, task_type=0, points=_route_points()))
    assert node.book.active.first_index == 0 and len(node.client.requests[-1].waypoints) == 4

    node = _Harness()
    node._receive(_message(travel_id=73, task_type=80, points=_route_points()))
    guard = node.book.active
    _accept(node)
    node._navigation(_route_status(guard, 4, 4, 7, state='GUARDING'))
    assert guard.progress_index == 4
    node._receive(_message(travel_id=73, task_type=0, points=_route_points()))
    node.cancel_client.futures[-1].resolve(success=True, message='zero thrust active')
    assert node.book.active.first_index == 3 and len(node.client.requests[-1].waypoints) == 1


# ---- 1123 版：0332 报紧急停船（0234 任务类型 40）、0014 推进设备权限切换、0093 规划参数、0221 绝对跟踪 ----

# 0332：收到时一包执行中的紧急停船 0234，刹停期间每秒一包，决策确认停稳时一包结束，之后不再发；刹停中重复的 0332 不重复报。
def test_stop_reports_emergency_stop_execution():
    node = _Harness()
    node._receive_stop(SimpleNamespace(data='{}'))
    assert _sent(node, '0234') == [STOP_RUNNING]
    node._receive_stop(SimpleNamespace(data='{}'))
    assert _sent(node, '0234') == [STOP_RUNNING]
    stop = node.stop_record
    node.stop_client.futures[0].resolve(accepted=True, planner_session='planner-a', task_id=8, reason='STOPPING')
    node._report_second()
    assert _sent(node, '0234') == [STOP_RUNNING] * 2
    node._navigation(_status(request_id=stop.request_id, state='STOPPED', task_id=8))
    node._navigation(_status(request_id=stop.request_id, state='STOPPED', task_id=8))
    node._report_second()
    assert _sent(node, '0234') == [STOP_RUNNING] * 2 + [dict(STOP_RUNNING, taskState=2)]


# 重试用完仍没得到决策确认：紧急停船报异常结束（taskState 3），errorInfo 写明原因，之后不再报。
def test_unconfirmed_stop_reports_abnormal_end():
    node = _Harness()
    node._receive_stop(SimpleNamespace(data='{}'))
    for _ in range(4):
        node.stop_retry_at = 0.
        node._try_stop()
    assert node.stop_record.state == 'STOP_UNKNOWN'
    ended = _sent(node, '0234')[-1]
    assert (ended['taskType'], ended['taskState']) == (40, 3) and '紧急停船' in ended['errorInfo']
    count = len(_sent(node, '0234'))
    node._report_second()
    node._try_stop()
    assert len(_sent(node, '0234')) == count


def _permission_message(**content):
    return SimpleNamespace(data=json.dumps({'head': {'sendPlatform': 1000}, 'content': dict(platform=1001, **content)}))


# 0014 把控制权从自主切走：0612 马上按新值报一次；正在执行的航线按 0235 的做法取消（零推力、不刹车），确认后发正常结束的
# 0234 和 taskState 2 的 0236；之后新任务一律拒收（0211 回 0001=0，0331 不回），切回自主后照常受理。
def test_permission_switch_away_terminates_and_refuses_tasks():
    node = _Harness()
    node._receive(_message(travel_id=61, points=_multi_points()))
    record = node.book.active
    _accept(node)
    node._receive_permission(_permission_message(driveMode=255, permissonNode=6, switchMode=3))
    assert _sent(node, '0612')[-1] == {'platform': 1001, 'driveMode': 0, 'currentPermission': 3}
    assert len(node.cancel_client.requests) == 1 and node.stop_client.requests == []
    node.cancel_client.futures[0].resolve(success=True, message='zero thrust active')
    assert record.state == 'ABORTED' and record.reason == 'Control permission moved to 3 by 0014'
    assert (_sent(node, '0234')[-1]['taskState'], _sent(node, '0234')[-1]['errorInfo']) == (2, '')
    assert [item['taskState'] for item in _sent(node, '0236')] == [1, 2]
    node._report_second()
    assert _sent(node, '0612')[-1]['currentPermission'] == 3
    requests = len(node.client.requests)
    node._receive(_message(travel_id=62))
    assert len(node.client.requests) == requests and node.waiting_record is None
    assert _sent(node, '0001')[-1] == {'state': 0}
    node._receive_position_hold(_hold_message())
    assert node.waiting_record is None and node.book.active is None and len(_sent(node, '0001')) == 2
    node._receive_permission(_permission_message(driveMode=255, switchMode=6))
    assert _sent(node, '0612')[-1]['currentPermission'] == 6 and len(node.cancel_client.requests) == 1
    node._receive(_message(travel_id=63))
    assert node.book.active is not None and node.book.active.leg.travel_id == 63


# 排队还没开始的任务直接作废（回 0001=0）；没有任务时切走控制权只记一笔。驾驶模式 0/1 改驾驶模式，
# 被夺权的正是自主而没给待切换模式时记为 7 控制释放。
def test_permission_switch_drops_a_queued_task_or_just_records():
    node = _Harness()
    node.client.ready = False
    node._receive(_message(travel_id=64))
    queued = node.waiting_record
    node._receive_permission(_permission_message(driveMode=1, permissonNode=6))
    assert node.permission == {'platform': 1001, 'driveMode': 1, 'currentPermission': 7}
    assert node.waiting_record is None and queued.state == 'ABORTED'
    assert queued.reason == 'Control permission moved to 7 by 0014 before navigation started'
    assert _sent(node, '0001') == [{'state': 0}] and node.cancel_client.requests == []
    idle = _Harness()
    idle._receive_permission(_permission_message(driveMode=255, switchMode=1))
    assert idle.notices[-1][0] == 'TASK_TERMINATE' and idle.cancel_client.requests == []


@pytest.mark.parametrize('content', [{}, {'driveMode': 3}, {'driveMode': 255}, {'driveMode': 255, 'switchMode': 9}])
def test_invalid_permission_is_dropped(content):
    node = _Harness()
    node._receive_permission(SimpleNamespace(data=json.dumps({'content': content})))
    assert node.notices[-1][0] == 'INVALID_TASK' and _sent(node, '0612') == []
    assert node.permission['currentPermission'] == 6


# 决策当前生效的避碰参数（主目录默认值附近）。
PARAMS = dict(enabled=True, restricted_visibility=False, colregs_enabled=True, safety_distance=20.0,
              sda_maneuver_margin=0.274, dwa_action_lead=-1.0, consider_range=2500.0, target_timeout=2.0,
              encounter_tcpa=120.0, encounter_dcpa_factor=1.5, dwa_pass_margin_time=5.0, dwa_return_angle_deg=25.0)


def _param_message(sender=1000, **content):
    return SimpleNamespace(data=json.dumps({'head': {'sendPlatform': sender}, 'content': content}))


# 0093 查询：交给决策（空改动），按决策给的当前值应答，applyState 0；执行平台回报文里的 platform。
def test_param_query_replies_with_the_effective_values():
    node = _Harness()
    node._receive_params(_param_message(platform=1001, paramOp=0))
    assert node.param_client.requests[-1].parameters_json == ''
    node.param_client.futures[-1].resolve(accepted=True, reason='QUERY', effective_json=json.dumps(PARAMS))
    reply = _sent(node, '0093')[-1]
    assert (reply['platform'], reply['paramOp'], reply['applyState']) == (1001, 0, 0)
    assert (reply['safetyDistance'], reply['preferredMargin'], reply['actionLead'], reply['returnAngle']) == (
        200, 55, -1, 250)
    assert node.param_effective == PARAMS and node.param_pending is None


# 0093 设置：按整数单位换成避碰参数交给决策；决策接受回 0、带新值；决策拒绝回 2、带原值。没带 platform 时回本侧 1001。
def test_param_set_is_applied_or_rejected_by_the_decision():
    node = _Harness()
    node.param_effective = dict(PARAMS)
    node._receive_params(_param_message(platform=1001, paramOp=1, safetyDistance=3704, preferredMargin=1015,
                                        actionLead=60))
    sent = json.loads(node.param_client.requests[-1].parameters_json)
    assert sent == pytest.approx(dict(safety_distance=370.4, sda_maneuver_margin=101.5 / 370.4, dwa_action_lead=60.0))
    applied = dict(PARAMS, **sent)
    node.param_client.futures[-1].resolve(accepted=True, reason='APPLIED', effective_json=json.dumps(applied))
    reply = _sent(node, '0093')[-1]
    assert (reply['paramOp'], reply['applyState'], reply['safetyDistance'], reply['preferredMargin'],
            reply['actionLead']) == (1, 0, 3704, 1015, 60)
    node._receive_params(_param_message(paramOp=1, safetyDistance=50))
    node.param_client.futures[-1].resolve(accepted=False, reason='hard_distance must be smaller than safety_distance',
                                          effective_json=json.dumps(applied))
    reply = _sent(node, '0093')[-1]
    assert (reply['applyState'], reply['safetyDistance'], reply['platform']) == (2, 3704, 1001)


# 帧不合法（超范围、JSON 解不开）回 3，不找决策。
def test_invalid_param_frames_reply_3_without_touching_the_decision():
    node = _Harness()
    node.param_effective = dict(PARAMS)
    node._receive_params(_param_message(paramOp=1, safetyDistance=10))
    node._receive_params(SimpleNamespace(data='{'))
    assert node.param_client.requests == []
    assert [reply['applyState'] for reply in _sent(node, '0093')] == [3, 3]
    assert _sent(node, '0093')[0]['safetyDistance'] == 200


# 请求和应答同一主题：收到自己刚发出的应答（发送平台是本侧）不当成请求；对端发来同样内容的帧照常处理。
def test_own_param_reply_is_not_treated_as_a_request():
    node = _Harness()
    node._receive_params(_param_message(paramOp=0))
    node.param_client.futures[-1].resolve(accepted=True, reason='QUERY', effective_json=json.dumps(PARAMS))
    reply = _sent(node, '0093')[-1]
    node._receive_params(SimpleNamespace(data=json.dumps({'head': {'sendPlatform': 1001}, 'content': reply})))
    assert len(node.param_client.requests) == 1 and len(_sent(node, '0093')) == 1
    node._receive_params(SimpleNamespace(data=json.dumps({'head': {'sendPlatform': 1000}, 'content': reply})))
    assert len(node.param_client.requests) == 2


# 决策服务不在、当前值不知道而要换算 preferredMargin 都回 2；决策没在时限内回复也回 2，迟到的回复只更新当前值；
# 导航状态里的 avoidance.parameters 也用来更新当前值。
def test_param_reply_when_the_decision_is_unavailable_late_or_unknown():
    node = _Harness()
    node.param_client.ready = False
    node._receive_params(_param_message(paramOp=0))
    assert _sent(node, '0093') == [{'platform': 1001, 'paramOp': 0, 'applyState': 2}]
    node.param_client.ready = True
    node._receive_params(_param_message(paramOp=1, preferredMargin=100))
    assert node.param_client.requests == [] and _sent(node, '0093')[-1]['applyState'] == 2
    node._receive_params(_param_message(paramOp=0))
    request, future, received, changes = node.param_pending
    node.param_pending = (request, future, received - 1.0, changes)
    node._param_tick()
    assert _sent(node, '0093')[-1]['applyState'] == 2 and node.param_pending is None
    future.resolve(accepted=True, reason='QUERY', effective_json=json.dumps(PARAMS))
    assert len(_sent(node, '0093')) == 3 and node.param_effective == PARAMS
    fresh = _Harness()
    status = json.loads(_status().data)
    status['avoidance'] = {'parameters': PARAMS}
    fresh._navigation(SimpleNamespace(data=json.dumps(status)))
    assert fresh.param_effective == PARAMS


# 0221 带 directType 1：按绝对跟踪提交（偏移在以正北为船头的坐标系里量），0236 原样带回 directType。
def test_absolute_track_task_is_submitted_with_the_north_frame():
    node = _Harness()
    node._receive_track(_track_message(directType=1, relativeDirect=90, taskId=42))
    request = node.track_client.requests[-1]
    assert request.offset_frame == TrackTarget.Request.FRAME_NORTH
    assert (request.offset_forward, request.offset_left) == (pytest.approx(0.0, abs=1e-9), pytest.approx(-50.0))
    _accept_track(node)
    feedback = _sent(node, '0236')[-1]
    assert (feedback['directType'], feedback['relativeDirect'], feedback['taskId']) == (1, 90.0, 42)
    assert _sent(node, '0234')[-1]['taskType'] == 32
