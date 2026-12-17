"""Run both bridge nodes against the fake Navis server (no robot needed).

All tests share one fake server, one pair of nodes and one test client node. Each test cleans up
the subscriptions and knobs it changes.
"""

import math
import threading
import time

import pytest
import rclpy
from fake_navis_server import FAKE_PNG, FakeNavis
from geometry_msgs.msg import Point32, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from navis_msgs.msg import Area, NavigationStatus, SlamStatus, Task, TaskPoint
from navis_msgs.srv import (
    DeleteTask,
    ExportMap,
    GetAreas,
    GetChargePoint,
    GetCostmap,
    GetMapImage,
    GetMapInfo,
    GetMapList,
    GetTask,
    GetVersions,
    MakePlan,
    NavInput,
    PixelToMap,
    RunRealtimeTask,
    RunTask,
    SetAreas,
    SetChargeLevel,
    SetTask,
)
from navis_test_utils import Harness, wait_for
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import BatteryState
from std_srvs.srv import SetBool, Trigger

from navis_controller.navis_http import NavisHTTPClient
from navis_controller.navis_websocket import NavisError, NavisWebsocketClient


@pytest.fixture(scope="module")
def h():
    fake = FakeNavis(publish_period=0.05)
    fake.start()
    rclpy.init()
    http = NavisHTTPClient(
        parameter_overrides=[
            Parameter("base_url", value=f"http://127.0.0.1:{fake.http_port}"),
        ]
    )
    ws = NavisWebsocketClient(
        parameter_overrides=[
            Parameter("ws_url", value=f"ws://127.0.0.1:{fake.ws_port}"),
            Parameter("reconnect_delay", value=0.2),
        ]
    )
    client = rclpy.create_node("navis_test_client")
    executor = MultiThreadedExecutor(num_threads=8)
    for node in (http, ws, client):
        executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    assert wait_for(lambda: fake.connections >= 1), "websocket node never connected"
    try:
        harness = Harness(fake, client)
        harness.ws = ws
        yield harness
    finally:
        executor.shutdown()
        spin_thread.join(timeout=5.0)
        for node in (client, ws, http):
            node.destroy_node()
        rclpy.shutdown()
        fake.stop()


# ----------------------------------------------------------------------------------------------
# HTTP node
# ----------------------------------------------------------------------------------------------


def test_logs_in_at_startup(h):
    assert h.fake.logins >= 1


def test_get_map_list(h):
    res = h.call(GetMapList, "/navis/get_map_list")
    assert res.success, res.message
    assert res.total == 1
    assert res.maps[0].map_name == "office"
    assert res.maps[0].id == 1671087653
    assert list(res.maps[0].tasks) == ["p1"]
    _, _, query, _ = [r for r in h.fake.http_requests if r[1] == "/map_list"][-1]
    assert query["page"] == "1" and query["limit"] == "-1" and query["sortType"] == ""


def test_get_map_info(h):
    res = h.call(GetMapInfo, "/navis/get_map_info", GetMapInfo.Request(map_name="office"))
    assert res.success, res.message
    assert (res.info.width, res.info.height) == (1200, 1000)
    assert res.info.resolution == pytest.approx(0.05)
    assert res.info.origin.position.x == pytest.approx(-10.0)
    assert res.info.origin.position.y == pytest.approx(-20.0)


def test_navis_error_is_reported(h):
    res = h.call(GetMapInfo, "/navis/get_map_info", GetMapInfo.Request(map_name="missing"))
    assert not res.success
    assert "map not found" in res.message


def test_get_map_image_saves_file(h, tmp_path):
    target = tmp_path / "maps" / "office.png"
    res = h.call(GetMapImage, "/navis/get_map_image", GetMapImage.Request(map_name="office", save_path=str(target)))
    assert res.success, res.message
    assert res.image.format == "png"
    assert bytes(res.image.data) == FAKE_PNG
    assert target.read_bytes() == FAKE_PNG


def test_get_map_image_error_body(h):
    res = h.call(GetMapImage, "/navis/get_map_image", GetMapImage.Request(map_name="missing"))
    assert not res.success
    assert "map not found" in res.message


def test_pixel_to_map(h):
    res = h.call(PixelToMap, "/navis/pixel_to_map", PixelToMap.Request(map_name="office", png_x=200.0, png_y=600.0))
    assert res.success, res.message
    assert res.position.x == pytest.approx(200 * 0.05 - 10.0)
    assert res.position.y == pytest.approx((1000 - 600) * 0.05 - 20.0)


def test_pixel_to_map_sends_whole_pixels(h):
    res = h.call(PixelToMap, "/navis/pixel_to_map", PixelToMap.Request(map_name="office", png_x=200.4, png_y=599.6))
    assert res.success, res.message
    _, _, query, _ = [r for r in h.fake.http_requests if r[1] == "/get_map/positon"][-1]
    assert (query["pngX"], query["pngY"]) == ("200", "600")


def test_export_map_uses_map_id(h, tmp_path):
    target = tmp_path / "office.zip"
    res = h.call(ExportMap, "/navis/export_map", ExportMap.Request(map_name="office", save_path=str(target)))
    assert res.success, res.message
    assert target.read_bytes().startswith(b"PK")
    _, _, query, _ = [r for r in h.fake.http_requests if r[1] == "/download_map_zip"][-1]
    assert query["id"] == "1671087653"


def test_export_map_unknown_reports_all_attempts(h):
    res = h.call(ExportMap, "/navis/export_map", ExportMap.Request(map_name="missing"))
    assert not res.success
    assert "id=missing" in res.message and "defeat" in res.message


def test_get_and_set_task(h):
    res = h.call(GetTask, "/navis/get_task", GetTask.Request(map_name="office", task_name="p1"))
    assert res.success, res.message
    assert len(res.task.points) == 2
    assert res.task.points[0].index == 1
    q = res.task.points[0].pose.orientation
    assert math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z) == pytest.approx(math.radians(78.24))

    task = res.task
    task.edited_name = "p1_copy"
    res = h.call(SetTask, "/navis/set_task", SetTask.Request(task=task))
    assert res.success, res.message
    body = h.fake.http_bodies("POST", "/set_task")[-1]
    assert body["editedName"] == "p1_copy"
    assert body["points"][0]["position"]["theta"] == pytest.approx(78.24)
    assert ("office", "p1_copy") in h.fake.tasks


def test_run_realtime_task_payload(h):
    point = TaskPoint()
    point.pose.position.x = 1.0
    point.pose.position.y = 2.0
    point.pose.orientation.z = math.sin(math.pi / 4)
    point.pose.orientation.w = math.cos(math.pi / 4)
    request = RunRealtimeTask.Request(mode="point", loop_time=2, points=[point])
    res = h.call(RunRealtimeTask, "/navis/run_realtime_task", request)
    h.fake.cancel_task()  # only the payload matters here; do not drive the simulated base away
    assert res.success, res.message
    body = h.fake.http_bodies("POST", "/realtime_task")[-1]
    assert body["mode"] == "point" and body["loopTime"] == 2
    assert body["points"][0]["position"] == pytest.approx({"x": 1.0, "y": 2.0, "theta": 90.0})


def test_empty_realtime_task_rejected(h):
    res = h.call(RunRealtimeTask, "/navis/run_realtime_task", RunRealtimeTask.Request(mode="point"))
    assert not res.success


def test_versions(h):
    res = h.call(GetVersions, "/navis/get_software_versions")
    assert res.success and [v.id for v in res.versions] == ["Navis Board", "Navis Brain", "Navis Bridge"]
    res = h.call(GetVersions, "/navis/get_device_versions")
    assert res.success and res.versions[0].type == "X-7010"


@pytest.mark.parametrize("http_401", [False, True], ids=["code_1012", "http_401"])
def test_relogin_after_token_expiry(h, http_401):
    h.fake.auth_error_as_http_401 = http_401
    try:
        before = h.fake.logins
        h.fake.expire_tokens()
        res = h.call(GetMapList, "/navis/get_map_list")
        assert res.success, res.message
        assert h.fake.logins == before + 1
    finally:
        h.fake.auth_error_as_http_401 = False


def test_slam_operate(h):
    request = NavInput.Request(file_name="office", op_type="start", id_type="navigation")
    res = h.call(NavInput, "/navis/slam_operate", request)
    assert res.result and res.success, res.message
    body = h.fake.http_bodies("POST", "/slam_operate")[-1]
    assert body == {"opType": "start", "idType": "navigation", "fileName": "office", "mapOperate": False}


# ----------------------------------------------------------------------------------------------
# Websocket node
# ----------------------------------------------------------------------------------------------


def test_heartbeat(h):
    pings = h.fake.pings
    assert wait_for(lambda: h.fake.pings >= pings + 2, timeout=4.0)


def test_always_subscribe_slam_status(h):
    assert wait_for(lambda: "/slam_status" in h.fake.subscriptions)
    sub, received = h.collect(SlamStatus, "/navis/slam_status")
    try:
        assert wait_for(lambda: received)
        assert received[0].navigation.state and received[0].navigation.name == "office"
    finally:
        h.client.destroy_subscription(sub)


def test_lazy_subscription(h):
    assert "/odom" not in h.fake.subscriptions
    sub, received = h.collect(Odometry, "/navis/odom")
    try:
        assert wait_for(lambda: "/odom" in h.fake.subscriptions, timeout=4.0)
        assert wait_for(lambda: received)
        msg = received[0]
        assert msg.header.frame_id == "map"  # "/map" from Navis
        assert msg.child_frame_id == "base_link"
        x, y, _, _, _ = h.fake.map_pose()  # the simulated base is standing still
        assert msg.pose.pose.position.x == pytest.approx(x)
        assert msg.pose.pose.position.y == pytest.approx(y)
    finally:
        h.client.destroy_subscription(sub)
    assert wait_for(lambda: "/odom" not in h.fake.subscriptions, timeout=4.0)


def test_battery_topic(h):
    sub, received = h.collect(BatteryState, "/navis/interface_management/BMS_status")
    try:
        assert wait_for(lambda: received, timeout=4.0)
        assert received[0].percentage == pytest.approx(0.76)
    finally:
        h.client.destroy_subscription(sub)


def test_nav_input(h):
    request = NavInput.Request(file_name="office", op_type="start", id_type="navigation")
    res = h.call(NavInput, "/navis/nav_input", request)
    assert res.result and res.success
    assert res.message == "start navigation success."
    assert h.fake.service_calls("/input/op")[-1]["args"] == {
        "file_name": "office",
        "op_type": "start",
        "id_type": "navigation",
    }


def test_concurrent_service_calls_get_their_own_response(h):
    # The "pause" call is answered after the "resume" call; each caller must still get its own answer.
    h.fake.service_delay = lambda service, args: 0.5 if args.get("pause") is True else 0.0
    try:
        pause = h.call_async(SetBool, "/navis/pause_task", SetBool.Request(data=True))
        resume = h.call_async(SetBool, "/navis/pause_task", SetBool.Request(data=False))
        assert wait_for(lambda: pause.done() and resume.done(), timeout=5.0)
        assert pause.result().message == "pause=True"
        assert resume.result().message == "pause=False"
    finally:
        h.fake.service_delay = lambda service, args: 0.0


def test_service_response_without_id(h):
    h.fake.echo_ids = False
    try:
        res = h.call(SetBool, "/navis/next_goal", SetBool.Request(data=True))
        assert res.success and res.message == "data=True"
    finally:
        h.fake.echo_ids = True


def test_charging_services(h):
    res = h.call(GetChargePoint, "/navis/get_charge_point")
    assert res.success
    assert res.charge_point.pose.position.x == pytest.approx(-6.903390407562256)
    res = h.call(
        SetChargeLevel, "/navis/set_charge_level", SetChargeLevel.Request(min_charge_level=20, max_charge_level=90)
    )
    assert res.success and (res.min_charge_level, res.max_charge_level) == (20, 90)
    assert h.call(Trigger, "/navis/set_charge_point").success


def square(name, x, y, half=0.125, is_block=True):
    corners = ((-half, -half), (half, -half), (half, half), (-half, half))
    return Area(
        id=name, title=name, is_block=is_block, enable=True, points=[Point32(x=x + a, y=y + b) for a, b in corners]
    )


def plan(h, start, goal, frame="map"):
    request = MakePlan.Request()
    for pose, (x, y) in ((request.start, start), (request.goal, goal)):
        pose.header.frame_id = frame
        pose.pose.position.x, pose.pose.position.y = x, y
    return h.call(MakePlan, "/navis/make_plan", request)


@pytest.fixture
def navigating(h):
    h.fake.set_navigation(True, "office")
    yield
    h.fake.set_navigation(False)
    h.fake.areas.clear()


def test_areas_round_trip_and_replace(h):
    try:
        for areas in ([square("a", 1.0, 2.0), square("b", -1.0, 0.5, is_block=False)], [square("c", 0.0, 0.0)], []):
            res = h.call(SetAreas, "/navis/set_areas", SetAreas.Request(map_name="office", areas=areas))
            assert res.success, res.message
            res = h.call(GetAreas, "/navis/get_areas", GetAreas.Request(map_name="office"))
            assert res.success
            assert res.areas == areas
        assert h.call(GetAreas, "/navis/get_areas", GetAreas.Request(map_name="other")).areas == []
    finally:
        h.fake.areas.clear()


def test_bad_areas_are_rejected(h):
    sent = len(h.fake.service_calls("/map_layer/set_areas"))
    assert not h.call(SetAreas, "/navis/set_areas", SetAreas.Request(map_name="")).success
    line = Area(id="line", points=[Point32(), Point32(x=1.0)])
    res = h.call(SetAreas, "/navis/set_areas", SetAreas.Request(map_name="office", areas=[line]))
    assert not res.success and "line" in res.message
    assert len(h.fake.service_calls("/map_layer/set_areas")) == sent


def test_blocked_area_in_costmap_and_plan(h, navigating):
    def cost(x, y):
        res = h.call(GetCostmap, "/navis/get_costmap")
        assert res.success, res.message
        grid = res.costmap
        assert grid.header.frame_id == "map"
        col = int((x - grid.info.origin.position.x) / grid.info.resolution)
        row = int((y - grid.info.origin.position.y) / grid.info.resolution)
        return grid.data[row * grid.info.width + col]

    assert cost(2.0, 1.0) == 0
    res = plan(h, (0.0, 1.0), (4.0, 1.0))
    assert res.success and res.plan.poses[-1].pose.position.x == pytest.approx(4.0)
    assert h.call(
        SetAreas, "/navis/set_areas", SetAreas.Request(map_name="office", areas=[square("a", 2.0, 1.0)])
    ).success
    assert (cost(2.0, 1.0), cost(1.0, 2.0)) == (99, 0)  # x and y are not mixed up
    res = plan(h, (0.0, 1.0), (4.0, 1.0))
    assert not res.success and res.message == "no path found"
    assert wait_for(lambda: "/move_base/global_costmap/costmap" not in h.fake.subscriptions)


def test_make_plan_errors(h, navigating):
    assert "odom" in plan(h, (0.0, 0.0), (1.0, 0.0), frame="odom").message
    h.fake.set_navigation(False)
    assert "make_plan failed" in plan(h, (0.0, 0.0), (1.0, 0.0)).message


def test_planning_only_cannot_command_the_robot(h, navigating):
    node = NavisWebsocketClient(
        namespace="sim",
        parameter_overrides=[
            Parameter("ws_url", value=f"ws://127.0.0.1:{h.fake.ws_port}"),
            Parameter("planning_only", value=True),
            Parameter("cmd_vel_enabled", value=True),  # must not matter
        ],
    )
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    start = len(h.fake.ws_received)
    try:
        assert wait_for(lambda: node._ws is not None)
        names = {name for name, _ in node.get_service_names_and_types_by_node("navis_websocket", "/sim")}
        assert {n for n in names if "/navis/" in n} == {
            f"/sim/navis/{n}" for n in ("get_areas", "set_areas", "get_costmap", "make_plan")
        }
        assert not [s.topic_name for s in node.subscriptions if "navis" in s.topic_name]

        # Every way to send a command is refused where messages leave the node
        for command in (
            lambda: node._send_twist(0.1, 0.0),
            lambda: node._nav_input_cb(NavInput.Request(op_type="start", id_type="navigation"), NavInput.Response()),
            lambda: node._cancel_task_cb(Trigger.Request(), Trigger.Response()),
            lambda: node._set_charging_cb(SetBool.Request(data=True), SetBool.Response()),
        ):
            with pytest.raises(NavisError, match="planning_only"):
                command()

        request = SetAreas.Request(map_name="office", areas=[square("a", 2.0, 1.0)])
        res = h.call(SetAreas, "/sim/navis/set_areas", request)
        assert not res.success and "_sim" in res.message and "office" not in h.fake.areas
        h.fake.set_navigation(True, "office_sim")
        request.map_name = "office_sim"
        assert h.call(SetAreas, "/sim/navis/set_areas", request).success
        assert h.call(GetCostmap, "/sim/navis/get_costmap").success
        goal = MakePlan.Request()
        goal.goal.pose.position.x = -1.0
        assert h.call(MakePlan, "/sim/navis/make_plan", goal).success
    finally:
        executor.shutdown()
        node.destroy_node()
    sent = [m for m in h.fake.ws_received[start:] if m.get("op") == "publish"]
    assert sent == []  # no stop command on shutdown either


def test_cancel_task(h):
    res = h.call(Trigger, "/navis/cancel_task")
    assert res.success
    assert wait_for(lambda: h.fake.published("/run_management/navi_task/cancel"))


def test_cmd_vel_gated_and_clamped(h):
    pub = h.client.create_publisher(Twist, "/navis/cmd_vel", 10)
    try:
        assert wait_for(lambda: pub.get_subscription_count() > 0)
        fast = Twist()
        fast.linear.x = 3.0
        fast.angular.z = -0.5

        for _ in range(5):  # disabled by default: nothing reaches Navis
            pub.publish(fast)
            time.sleep(0.05)
        time.sleep(0.3)
        assert h.fake.published("/cmd_vel") == []

        assert h.call(SetBool, "/navis/enable_cmd_vel", SetBool.Request(data=True)).success

        def sent():
            pub.publish(fast)
            return h.fake.published("/cmd_vel")

        assert wait_for(sent)
        cmd = h.fake.published("/cmd_vel")[0]
        assert cmd["linear"]["x"] == pytest.approx(1.5)  # clamped
        assert cmd["angular"]["z"] == pytest.approx(-0.5)

        assert h.call(SetBool, "/navis/enable_cmd_vel", SetBool.Request(data=False)).success
        stop = h.fake.published("/cmd_vel")[-1]
        assert stop["linear"]["x"] == 0.0 and stop["angular"]["z"] == 0.0
    finally:
        h.client.destroy_publisher(pub)


def is_stop(cmd) -> bool:
    return cmd["linear"]["x"] == 0.0 and cmd["angular"]["z"] == 0.0


def test_cmd_vel_timeout_sends_stop(h):
    pub = h.client.create_publisher(Twist, "/navis/cmd_vel", 10)
    try:
        assert wait_for(lambda: pub.get_subscription_count() > 0)
        assert h.call(SetBool, "/navis/enable_cmd_vel", SetBool.Request(data=True)).success
        before = len(h.fake.published("/cmd_vel"))
        slow = Twist()
        slow.angular.z = 0.1

        def sent():
            pub.publish(slow)
            return len(h.fake.published("/cmd_vel")) > before

        assert wait_for(sent)
        last_publish = time.monotonic()  # the publisher now goes quiet, as if it crashed

        def stopped():
            cmds = h.fake.published("/cmd_vel")[before:]
            return cmds and is_stop(cmds[-1])

        assert wait_for(stopped, timeout=2.0), "no stop after navis/cmd_vel went quiet"
        assert time.monotonic() - last_publish >= 0.4  # cmd_vel_timeout = 0.5 s
        count = len(h.fake.published("/cmd_vel"))
        time.sleep(0.8)
        assert len(h.fake.published("/cmd_vel")) == count, "stop must be sent once, not repeated"
    finally:
        h.call(SetBool, "/navis/enable_cmd_vel", SetBool.Request(data=False))
        h.client.destroy_publisher(pub)


def test_cmd_vel_runtime_parameters(h):
    pub = h.client.create_publisher(Twist, "/navis/cmd_vel", 10)
    joy = "/run_management/virtual_joy"
    try:
        assert wait_for(lambda: pub.get_subscription_count() > 0)
        assert h.ws.set_parameters([Parameter("max_linear_speed", value=0.2)])[0].successful
        assert h.call(SetBool, "/navis/enable_cmd_vel", SetBool.Request(data=True)).success

        # The topic cannot be switched while forwarding is enabled
        assert not h.ws.set_parameters([Parameter("cmd_vel_topic", value=joy)])[0].successful

        fast = Twist()
        fast.linear.x = 1.0
        before = len(h.fake.published("/cmd_vel"))

        def sent():
            pub.publish(fast)
            return len(h.fake.published("/cmd_vel")) > before

        assert wait_for(sent)
        assert h.fake.published("/cmd_vel")[before]["linear"]["x"] == pytest.approx(0.2)

        assert h.call(SetBool, "/navis/enable_cmd_vel", SetBool.Request(data=False)).success
        assert h.ws.set_parameters([Parameter("cmd_vel_topic", value=joy)])[0].successful
        assert h.call(SetBool, "/navis/enable_cmd_vel", SetBool.Request(data=True)).success

        def sent_joy():
            pub.publish(fast)
            return h.fake.published(joy)

        assert wait_for(sent_joy)
        assert h.fake.published(joy)[0]["linear"]["x"] == pytest.approx(0.2)
    finally:
        h.call(SetBool, "/navis/enable_cmd_vel", SetBool.Request(data=False))
        h.ws.set_parameters([Parameter("cmd_vel_topic", value="/cmd_vel"), Parameter("max_linear_speed", value=1.5)])
        h.client.destroy_publisher(pub)


def test_stop_on_shutdown(h):
    node = NavisWebsocketClient(
        namespace="shutdown_test",
        parameter_overrides=[
            Parameter("ws_url", value=f"ws://127.0.0.1:{h.fake.ws_port}"),
            Parameter("cmd_vel_enabled", value=True),
            Parameter("cmd_vel_timeout", value=0.0),  # only the shutdown may stop it
        ],
    )
    try:
        assert wait_for(lambda: node._ws is not None)
        before = len(h.fake.published("/cmd_vel"))
        slow = Twist()
        slow.angular.z = 0.1
        node._cmd_vel_cb(slow)
        assert wait_for(lambda: len(h.fake.published("/cmd_vel")) > before)
        assert not is_stop(h.fake.published("/cmd_vel")[-1])
    finally:
        node.destroy_node()
    assert is_stop(h.fake.published("/cmd_vel")[-1])


def test_initialpose(h):
    pub = h.client.create_publisher(PoseWithCovarianceStamped, "/navis/initialpose", 10)
    try:
        assert wait_for(lambda: pub.get_subscription_count() > 0)
        msg = PoseWithCovarianceStamped()
        msg.header.stamp.sec = 42
        msg.pose.pose.position.x = 3.0
        msg.pose.pose.orientation.w = 1.0
        pub.publish(msg)
        assert wait_for(lambda: h.fake.published("/initialpose"))
        sent = h.fake.published("/initialpose")[-1]
        assert sent["header"]["frame_id"] == "map"  # default when empty
        assert sent["header"]["stamp"]["secs"] == 42
        assert sent["pose"]["pose"]["position"]["x"] == 3.0
        assert len(sent["pose"]["covariance"]) == 36
    finally:
        h.client.destroy_publisher(pub)


# ----------------------------------------------------------------------------------------------
# Navigation to a pose (the fake simulates the base driving to each task point)
# ----------------------------------------------------------------------------------------------


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pose_of(odom: Odometry) -> tuple[float, float, float]:
    p = odom.pose.pose
    return p.position.x, p.position.y, yaw_of(p.orientation)


def task_point(x: float, y: float, yaw: float) -> TaskPoint:
    point = TaskPoint()
    point.pose.position.x = x
    point.pose.position.y = y
    point.pose.orientation.z = math.sin(yaw / 2)
    point.pose.orientation.w = math.cos(yaw / 2)
    point.point_type = TaskPoint.POINT_TYPE_NAVIGATION
    point.index = 1
    point.is_new = True
    return point


class Navigation:
    """Collects /navis/odom (map pose) and global_status while a test drives the simulated base."""

    def __init__(self, h):
        self.h = h
        h.fake.set_navigation(True, "office")
        self._odom_sub, self.odom = h.collect(Odometry, "/navis/odom")
        self._status_sub, self.status = h.collect(NavigationStatus, "/navis/run_management/global_status")
        assert wait_for(lambda: self.odom and self.status, timeout=4.0), "no /odom or global_status"
        self.mark = 0

    def start(self) -> None:
        """Call right before sending a task: later checks only look at status messages after this."""
        self.mark = len(self.status)

    def saw(self, status: int) -> bool:
        return any(s.status == status for s in self.status[self.mark :])

    def finished(self, status: int, timeout: float) -> bool:
        return wait_for(
            lambda: self.saw(NavigationStatus.TASK_IN_PROGRESS) and self.status[-1].status == status, timeout
        )

    def standstill_pose(self) -> tuple[float, float, float]:
        def still():
            t = self.odom[-1].twist.twist
            return t.linear.x == 0.0 and t.angular.z == 0.0

        assert wait_for(still, timeout=2.0), "the simulated base did not stop"
        time.sleep(0.15)  # a fresh message after the stop
        return pose_of(self.odom[-1])

    def close(self) -> None:
        self.h.fake.cancel_task()
        self.h.client.destroy_subscription(self._odom_sub)
        self.h.client.destroy_subscription(self._status_sub)


def assert_at(pose, goal, xy_tol: float = 0.05, yaw_tol: float = math.radians(2.0)) -> None:
    x, y, yaw = pose
    gx, gy, gyaw = goal
    assert math.hypot(gx - x, gy - y) < xy_tol, f"ended at ({x:.3f}, {y:.3f}), goal ({gx:.3f}, {gy:.3f})"
    heading_error = math.atan2(math.sin(gyaw - yaw), math.cos(gyaw - yaw))
    assert abs(heading_error) < yaw_tol, f"heading {math.degrees(yaw):.1f} deg, goal {math.degrees(gyaw):.1f} deg"


def test_realtime_task_reaches_pose(h):
    nav = Navigation(h)
    try:
        x, y, _ = pose_of(nav.odom[-1])
        goal = (x + 0.6, y - 0.4, math.radians(-120.0))
        nav.start()
        request = RunRealtimeTask.Request(mode="point", points=[task_point(*goal)])
        res = h.call(RunRealtimeTask, "/navis/run_realtime_task", request)
        assert res.success, res.message
        assert nav.finished(NavigationStatus.TASK_COMPLETED, timeout=15.0), "task did not complete"
        assert_at(nav.standstill_pose(), goal)
    finally:
        nav.close()


def test_stored_task_reaches_pose_at_its_speed(h):
    nav = Navigation(h)
    task = Task(task_name="waypoint_test", map_name="office", mode=Task.MODE_POINT, speed=0.3)
    task.evadible = Task.OBSTACLE_STOP
    try:
        x, y, yaw = pose_of(nav.odom[-1])
        goal = (x + 1.0 * math.cos(yaw), y + 1.0 * math.sin(yaw), yaw + math.radians(90.0))  # 1 m ahead, then left
        task.points = [task_point(*goal)]
        assert h.call(SetTask, "/navis/set_task", SetTask.Request(task=task)).success
        nav.start()
        res = h.call(RunTask, "/navis/run_task", RunTask.Request(map_name="office", task_name="waypoint_test"))
        assert res.success, res.message
        assert nav.finished(NavigationStatus.TASK_COMPLETED, timeout=15.0), "task did not complete"
        assert_at(nav.standstill_pose(), goal)
        peak = max(abs(m.twist.twist.linear.x) for m in nav.odom)
        assert 0.2 < peak <= 0.3 + 1e-6, f"peak speed {peak:.3f} m/s, task speed 0.3 m/s"
    finally:
        nav.close()
        h.call(DeleteTask, "/navis/delete_task", DeleteTask.Request(map_name="office", task_name="waypoint_test"))
    assert ("office", "waypoint_test") not in h.fake.tasks


def test_cancel_stops_navigation(h):
    nav = Navigation(h)
    try:
        x, y, _ = pose_of(nav.odom[-1])
        nav.start()
        request = RunRealtimeTask.Request(mode="point", points=[task_point(x + 5.0, y, 0.0)])
        assert h.call(RunRealtimeTask, "/navis/run_realtime_task", request).success
        assert wait_for(lambda: nav.saw(NavigationStatus.TASK_IN_PROGRESS) and nav.odom[-1].twist.twist.linear.x > 0)
        assert h.call(Trigger, "/navis/cancel_task").success
        assert nav.finished(NavigationStatus.TASK_CANCELLED, timeout=3.0)
        x_end, _, _ = nav.standstill_pose()
        assert x_end < x + 4.0
    finally:
        nav.close()


def test_task_rejected_without_navigation(h):
    h.fake.set_navigation(False)
    try:
        request = RunRealtimeTask.Request(mode="point", points=[task_point(0.0, 0.0, 0.0)])
        res = h.call(RunRealtimeTask, "/navis/run_realtime_task", request)
        assert not res.success
        assert "navigation is not running" in res.message
    finally:
        h.fake.set_navigation(True, "office")


def test_reconnect(h):
    before = h.fake.connections
    h.fake.drop_connections()
    assert wait_for(lambda: h.fake.connections > before, timeout=5.0)
    assert wait_for(lambda: "/slam_status" in h.fake.subscriptions, timeout=4.0)
    res = h.call(SetBool, "/navis/set_obstacle_avoidance", SetBool.Request(data=False))
    assert res.success and res.message == "data=False"
