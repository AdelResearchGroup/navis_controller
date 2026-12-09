"""Interactive waypoint check: navigate the robot to a pose on a map and measure how well it arrives.

Run it standing next to the robot, with the e-stop and the RC transmitter in reach and a clear path
to the goal:

    pixi run waypoint-check --robot-ip 192.168.6.102 --map office --goal 2.0 1.5 90
    pixi run waypoint-check --robot-ip 192.168.6.102 --relative 1.0 0.0 90   # 1 m ahead, then face left

It runs its own navis_http and navis_websocket bridges and asks for confirmation before anything
that changes the robot's state:

  1. preflight: the map exists, nothing else (mapping, recording, another task) is running, the
     goal is inside the map and at most --max-distance from the robot
  2. starts navigation on the map if it is not running yet (this loads the map and localization;
     the base does not move). Navigation started here is stopped again at the end.
  3. optional --initial-pose: re-localize the robot first
  4. shows the robot's map pose (/odom) for you to compare with the Navis web UI
  5. drives to the goal: a temporary stored task with --speed and "stop at obstacles" (deleted again
     afterwards), or with --realtime a real-time task (Navis's own speed)
  6. reports status, distance to go and heading error while driving, then the final position and
     heading error, path length and time. A heading that matches the goal only if theta is read in
     the other unit (degrees vs radians) is reported, with the fix for task_theta_in_degrees.
  7. optionally drives back to the start pose

On an error, Ctrl-C or "q" it cancels the running task. The odometry and status messages are written
to log/waypoint_check_<time>.csv. Try it without the robot against the fake server:

    pixi run fake-navis
    pixi run waypoint-check --robot-ip 127.0.0.1 --relative 1.0 0.5 -90
"""

import argparse
import csv
import math
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from navis_msgs.msg import NavigationStatus, RobotStatus, SlamStatus, Task, TaskPoint, TaskStatus
from navis_msgs.srv import DeleteTask, GetMapInfo, GetMapList, NavInput, RunRealtimeTask, RunTask, SetTask
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from navis_controller.navis_http import NavisHTTPClient
from navis_controller.navis_websocket import NavisWebsocketClient

CONFIG_DIR = Path(__file__).resolve().parent.parent / "config"
LOG_DIR = Path(__file__).resolve().parent.parent / "log"
NAVIGATION_START_TIMEOUT = 90.0  # s, starting navigation loads the 3D map
TASK_START_TIMEOUT = 10.0  # s until global_status must report the task in progress
STILL_XY = 0.01  # m over STILL_WINDOW counts as standing still
STILL_YAW = math.radians(0.5)
STILL_WINDOW = 0.5  # s
MAX_SPEED = 0.5  # m/s, hard limit for --speed in this script

STATUS_NAMES = {
    NavigationStatus.WAITING_FOR_TASK: "waiting for task",
    NavigationStatus.TASK_IN_PROGRESS: "in progress",
    NavigationStatus.TASK_CANCELLED: "cancelled",
    NavigationStatus.TASK_COMPLETED: "completed",
    NavigationStatus.TASK_INTERRUPTED: "interrupted",
    NavigationStatus.TASK_PAUSED: "paused",
    NavigationStatus.LOCALIZATION_LOST: "localization lost",
    NavigationStatus.ABNORMAL: "abnormal (goal unreachable?)",
    NavigationStatus.TASK_ABNORMALLY_PAUSED: "abnormally paused",
    NavigationStatus.CHARGING: "charging",
}
FAILED = {
    NavigationStatus.TASK_CANCELLED,
    NavigationStatus.TASK_INTERRUPTED,
    NavigationStatus.LOCALIZATION_LOST,
    NavigationStatus.ABNORMAL,
    NavigationStatus.TASK_ABNORMALLY_PAUSED,
    NavigationStatus.CHARGING,
}


class Quit(Exception):
    pass


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def status_name(status: int) -> str:
    return STATUS_NAMES.get(status, f"status {status}")


@dataclass
class Pose:
    x: float
    y: float
    yaw: float

    def __str__(self) -> str:
        return f"({self.x:+.3f}, {self.y:+.3f}) m, heading {math.degrees(self.yaw):+.1f} deg"

    def distance_to(self, other: "Pose") -> float:
        return math.hypot(other.x - self.x, other.y - self.y)


@dataclass
class Sample:
    t: float
    pose: Pose
    v: float
    w: float


class Monitor:
    """Collects the map pose, navigation status and robot state from the bridge."""

    def __init__(self, node):
        self._lock = threading.Lock()
        self.odom: list[Sample] = []
        self.status: list[tuple[float, NavigationStatus]] = []
        self.task_status: TaskStatus | None = None
        self.localization_lost: bool | None = None
        self.slam: SlamStatus | None = None
        self.robot: RobotStatus | None = None
        node.create_subscription(Odometry, "/navis/odom", self._on_odom, 50)
        node.create_subscription(NavigationStatus, "/navis/run_management/global_status", self._on_status, 50)
        node.create_subscription(TaskStatus, "/navis/run_management/task_status", self._on_task_status, 10)
        node.create_subscription(Bool, "/navis/localization_lost", self._on_lost, 10)
        node.create_subscription(SlamStatus, "/navis/slam_status", self._on_slam, 10)
        node.create_subscription(RobotStatus, "/navis/interface_management/robot_status", self._on_robot, 10)

    def _on_odom(self, m: Odometry) -> None:
        p, t = m.pose.pose, m.twist.twist
        s = Sample(time.monotonic(), Pose(p.position.x, p.position.y, yaw_of(p.orientation)), t.linear.x, t.angular.z)
        with self._lock:
            self.odom.append(s)

    def _on_status(self, m: NavigationStatus) -> None:
        with self._lock:
            self.status.append((time.monotonic(), m))

    def _on_task_status(self, m: TaskStatus) -> None:
        self.task_status = m

    def _on_lost(self, m: Bool) -> None:
        self.localization_lost = m.data

    def _on_slam(self, m: SlamStatus) -> None:
        self.slam = m

    def _on_robot(self, m: RobotStatus) -> None:
        self.robot = m

    def pose(self) -> Pose | None:
        with self._lock:
            return self.odom[-1].pose if self.odom else None

    def odom_since(self, t0: float) -> list[Sample]:
        with self._lock:
            return [s for s in self.odom if s.t >= t0]

    def status_since(self, t0: float) -> list[NavigationStatus]:
        with self._lock:
            return [m for t, m in self.status if t >= t0]

    def last_status(self) -> NavigationStatus | None:
        with self._lock:
            return self.status[-1][1] if self.status else None

    def standing_still(self) -> bool:
        now = time.monotonic()
        recent = self.odom_since(now - STILL_WINDOW)
        if len(recent) < 2 or recent[0].t > now - STILL_WINDOW + 0.2:
            return False  # too few samples to tell
        a, b = recent[0].pose, recent[-1].pose
        return a.distance_to(b) < STILL_XY and abs(wrap(b.yaw - a.yaw)) < STILL_YAW


@dataclass
class Result:
    reached: bool  # Navis reported the task completed
    final: Pose
    position_error: float
    heading_error: float
    path_length: float
    duration: float
    peak_v: float
    status: str


class WaypointCheck:
    def __init__(self, args):
        self.args = args
        self.t_start = time.monotonic()
        self.temp_tasks: list[tuple[str, str]] = []  # (map, task) created here, deleted at the end
        self.task_running = False
        self.started_navigation = False
        self.map_name = ""
        self.map_bounds: tuple[float, float, float, float] | None = None  # x_min, y_min, x_max, y_max

        params = ["--ros-args", "--params-file", str(CONFIG_DIR / "navis.yaml")]
        rclpy.init(args=params, signal_handler_options=SignalHandlerOptions.NO)  # Ctrl-C -> KeyboardInterrupt
        self.http = NavisHTTPClient(
            parameter_overrides=[
                Parameter("base_url", value=f"http://{args.robot_ip}:{args.http_port}"),
                Parameter("task_theta_in_degrees", value=not args.theta_radians),
            ]
        )
        self.ws = NavisWebsocketClient(
            parameter_overrides=[Parameter("ws_url", value=f"ws://{args.robot_ip}:{args.ws_port}")]
        )
        self.node = rclpy.create_node("navis_waypoint_check")
        self.monitor = Monitor(self.node)
        self.initialpose_pub = self.node.create_publisher(PoseWithCovarianceStamped, "/navis/initialpose", 10)
        self._clients = {}
        self.executor = MultiThreadedExecutor(num_threads=6)
        for node in (self.http, self.ws, self.node):
            self.executor.add_node(node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    # ------------------------------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------------------------------

    @staticmethod
    def wait_for(condition, timeout: float, period: float = 0.05) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if condition():
                return True
            time.sleep(period)
        return bool(condition())

    @staticmethod
    def ask(question: str) -> bool:
        """y = go, s/n = skip, q = quit."""
        while True:
            answer = input(f"\n{question} [y]es / [s]kip / [q]uit: ").strip().lstrip("﻿").lower()
            if answer in ("y", "yes"):
                return True
            if answer in ("s", "skip", "n", "no"):
                return False
            if answer in ("q", "quit"):
                raise Quit

    def call(self, srv_type, name: str, request=None, timeout: float = 15.0):
        key = (srv_type, name)
        if key not in self._clients:
            client = self.node.create_client(srv_type, name)
            if not client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError(f"service {name} not available")
            self._clients[key] = client
        future = self._clients[key].call_async(request if request is not None else srv_type.Request())
        if not self.wait_for(future.done, timeout):
            raise RuntimeError(f"{name} did not respond within {timeout:.0f} s")
        return future.result()

    def navigation_input(self, service: str, op_type: str) -> NavInput.Response:
        request = NavInput.Request(file_name=self.map_name, op_type=op_type, id_type=NavInput.Request.ID_NAVIGATION)
        return self.call(NavInput, service, request, timeout=60.0)

    def navigation_running(self, map_name: str | None = None) -> bool:
        slam = self.monitor.slam
        if slam is None or not slam.navigation.state:
            return False
        return map_name is None or slam.navigation.name == map_name

    def wait_standstill(self, timeout: float = 5.0) -> bool:
        return self.wait_for(self.monitor.standing_still, timeout)

    def inside_map(self, pose: Pose) -> bool:
        if self.map_bounds is None:
            return True
        x_min, y_min, x_max, y_max = self.map_bounds
        return x_min <= pose.x <= x_max and y_min <= pose.y <= y_max

    # ------------------------------------------------------------------------------------------
    # Steps
    # ------------------------------------------------------------------------------------------

    def preflight(self) -> None:
        print(f"Connecting to Navis at {self.args.robot_ip} ...")
        if not self.wait_for(lambda: self.ws._ws is not None, 10.0):
            raise RuntimeError("no websocket connection to Navis")
        if not self.wait_for(lambda: self.monitor.slam is not None, 5.0):
            raise RuntimeError("no /slam_status from Navis")

        maps = self.call(GetMapList, "/navis/get_map_list")
        if not maps.success:
            raise RuntimeError(f"could not list maps: {maps.message}")
        names = [m.map_name for m in maps.maps]
        slam = self.monitor.slam
        self.map_name = self.args.map or (slam.navigation.name if slam.navigation.state else "")
        if not self.map_name:
            raise RuntimeError(f"navigation is not running; choose a map with --map (maps: {', '.join(names)})")
        if self.map_name not in names:
            raise RuntimeError(f"map {self.map_name!r} not found (maps: {', '.join(names)})")

        info = self.call(GetMapInfo, "/navis/get_map_info", GetMapInfo.Request(map_name=self.map_name))
        if info.success and info.info.resolution > 0:
            m = info.info
            x0, y0 = m.origin.position.x, m.origin.position.y
            self.map_bounds = (x0, y0, x0 + m.width * m.resolution, y0 + m.height * m.resolution)
            print(
                f"Map {self.map_name!r}: x {self.map_bounds[0]:.1f} .. {self.map_bounds[2]:.1f} m, "
                f"y {self.map_bounds[1]:.1f} .. {self.map_bounds[3]:.1f} m"
            )
        else:
            print(
                f"  ! no map info for {self.map_name!r} ({info.message}); cannot check that the goal is inside the map"
            )

        busy = [
            n
            for n, s in (("3D mapping", slam.mapping_3d), ("2D mapping", slam.mapping_2d), ("recording", slam.record))
            if s.state
        ]
        if busy:
            raise RuntimeError(f"{', '.join(busy)} is running; stop it first")

    def ensure_navigation(self) -> None:
        if self.navigation_running(self.map_name):
            print(f"Navigation is running on {self.map_name!r}.")
            return
        slam = self.monitor.slam
        if slam.navigation.state:
            other = slam.navigation.name
            if not self.ask(f"Navigation is running on {other!r}. Stop it and start navigation on {self.map_name!r}?"):
                raise Quit
            self.navigation_input("/navis/nav_input", NavInput.Request.OP_STOP)
            if not self.wait_for(lambda: not self.navigation_running(), 60.0, period=0.2):
                raise RuntimeError(f"navigation on {other!r} did not stop")
        elif not self.ask(f"Start navigation on {self.map_name!r} (loads the map and localization, no motion)?"):
            raise Quit
        print(f"Starting navigation on {self.map_name!r} (can take up to {NAVIGATION_START_TIMEOUT:.0f} s) ...")
        response = self.navigation_input("/navis/slam_operate", NavInput.Request.OP_START)
        self.started_navigation = True
        if not self.wait_for(lambda: self.navigation_running(self.map_name), NAVIGATION_START_TIMEOUT, period=0.2):
            raise RuntimeError(f"navigation did not start (slam_operate: {response.message!r})")
        print("  navigation started")

    def set_initial_pose(self, pose: Pose) -> None:
        if not self.ask(f"Set the initial pose to {pose}?"):
            return
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x = pose.x
        msg.pose.pose.position.y = pose.y
        msg.pose.pose.orientation.z = math.sin(pose.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(pose.yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25  # as RViz sends it
        msg.pose.covariance[35] = 0.068
        self.initialpose_pub.publish(msg)
        print("  initial pose sent; waiting for localization ...")
        time.sleep(3.0)

    def check_localization(self) -> Pose:
        if not self.wait_for(lambda: self.monitor.pose() is not None, 5.0):
            raise RuntimeError("no map pose on /odom; is the robot localized? (try --initial-pose)")
        self.wait_for(lambda: self.monitor.last_status() is not None and self.monitor.robot is not None, 3.0)
        pose = self.monitor.pose()
        robot, status = self.monitor.robot, self.monitor.last_status()
        print("\nRobot state:")
        print(f"  map pose (/odom): {pose}")
        if status is not None:
            print(f"  navigation: {status_name(status.status)} {status.text}".rstrip())
        if robot is not None:
            print(
                f"  control_mode={robot.control_mode} (1 = idle/command, 3 = RC joystick)  fault_code={robot.fault_code}"
            )
        if self.monitor.localization_lost:
            raise RuntimeError("Navis reports localization lost; set an initial pose (--initial-pose or web UI)")
        if not self.inside_map(pose):
            raise RuntimeError("the robot's pose is outside the map; it is not localized correctly")
        if status is not None and status.status in (
            NavigationStatus.TASK_IN_PROGRESS,
            NavigationStatus.TASK_PAUSED,
            NavigationStatus.TASK_ABNORMALLY_PAUSED,
        ):
            raise RuntimeError(f"another task is {status_name(status.status)}; cancel it first")
        if robot is not None and robot.fault_code != 0 and not self.ask(f"fault_code is {robot.fault_code}. Continue?"):
            raise Quit
        if robot is not None and robot.control_mode == RobotStatus.CONTROL_MODE_JOYSTICK:
            print("  ! the RC joystick is in control; Navis probably cannot drive the base")
        if not self.wait_standstill(3.0):
            raise RuntimeError("the robot is not standing still")
        if not self.ask("Does this pose match the robot's position in the Navis web UI?"):
            raise Quit
        return pose

    def goal_from_args(self, start: Pose) -> Pose:
        if self.args.goal is not None:
            x, y, heading = self.args.goal
            return Pose(x, y, wrap(math.radians(heading)))
        forward, left, turn = self.args.relative
        c, s = math.cos(start.yaw), math.sin(start.yaw)
        return Pose(
            start.x + c * forward - s * left, start.y + s * forward + c * left, wrap(start.yaw + math.radians(turn))
        )

    def check_goal(self, start: Pose, goal: Pose) -> None:
        if not self.inside_map(goal):
            raise RuntimeError(f"goal {goal} is outside the map")
        distance = start.distance_to(goal)
        if distance > self.args.max_distance:
            raise RuntimeError(
                f"goal is {distance:.2f} m away; more than --max-distance {self.args.max_distance:.1f} m"
            )

    def send_task(self, label: str, goal: Pose) -> None:
        point = TaskPoint()
        point.pose.position.x = goal.x
        point.pose.position.y = goal.y
        point.pose.orientation.z = math.sin(goal.yaw / 2)
        point.pose.orientation.w = math.cos(goal.yaw / 2)
        point.point_type = TaskPoint.POINT_TYPE_NAVIGATION
        point.index = 1
        point.is_new = True
        if self.args.realtime:
            request = RunRealtimeTask.Request(mode=RunRealtimeTask.Request.MODE_POINT, loop_time=1, points=[point])
            response = self.call(RunRealtimeTask, "/navis/run_realtime_task", request)
            if not response.success:
                raise RuntimeError(f"real-time task rejected: {response.message}")
            return
        name = time.strftime(f"waypoint_check_{label}_%Y%m%d_%H%M%S")
        task = Task(task_name=name, map_name=self.map_name, mode=Task.MODE_POINT, speed=self.args.speed, points=[point])
        task.evadible = Task.OBSTACLE_AVOID if self.args.avoid_obstacles else Task.OBSTACLE_STOP
        task.remark = "temporary task of tools/waypoint_check.py"
        response = self.call(SetTask, "/navis/set_task", SetTask.Request(task=task))
        if not response.success:
            raise RuntimeError(f"could not create temporary task {name!r}: {response.message}")
        self.temp_tasks.append((self.map_name, name))
        response = self.call(RunTask, "/navis/run_task", RunTask.Request(map_name=self.map_name, task_name=name))
        if not response.success:
            raise RuntimeError(f"task {name!r} rejected: {response.message}")

    def cancel(self, reason: str) -> None:
        print(f"  cancelling the task ({reason})")
        try:
            self.call(Trigger, "/navis/cancel_task", timeout=5.0)
        except Exception as e:  # noqa: BLE001
            print(f"  ! cancel failed: {e}; STOP THE ROBOT with the e-stop or RC transmitter")
            return
        self.task_running = False
        if not self.wait_standstill(5.0):
            print("  ! the robot is still moving 5 s after the cancel; STOP IT with the e-stop or RC transmitter")

    def drive(self, label: str, start: Pose, goal: Pose) -> Result | None:
        distance = start.distance_to(goal)
        turn = math.degrees(wrap(goal.yaw - start.yaw))
        speed = "Navis default speed (real-time task)" if self.args.realtime else f"{self.args.speed:.2f} m/s"
        obstacles = "go around obstacles" if self.args.avoid_obstacles else "stop at obstacles"
        print(f"\n{label.capitalize()}: from {start}")
        print(f"  to   {goal}")
        print(f"  {distance:.2f} m, heading change {turn:+.1f} deg, {speed}, {obstacles}")
        if not self.ask(f"Drive to this pose ({label})?"):
            return None
        timeout = self.args.timeout or 30.0 + 3.0 * distance / (self.args.speed if not self.args.realtime else 0.3)

        t0 = time.monotonic()
        self.send_task(label, goal)
        self.task_running = True
        if not self.wait_for(
            lambda: any(s.status == NavigationStatus.TASK_IN_PROGRESS for s in self.monitor.status_since(t0)),
            TASK_START_TIMEOUT,
        ):
            last = self.monitor.last_status()
            self.cancel("task did not start")
            raise RuntimeError(
                f"Navis did not report the task in progress within {TASK_START_TIMEOUT:.0f} s "
                f"(global_status: {status_name(last.status) if last else 'none'})"
            )

        final_status = None
        next_print = 0.0
        while True:
            now = time.monotonic()
            status = self.monitor.last_status()
            pose = self.monitor.pose()
            if now >= next_print and pose is not None:
                next_print = now + 1.0
                ts = self.monitor.task_status
                reached = " goal reached" if ts is not None and ts.is_goal_reached else ""
                print(
                    f"  {now - t0:5.1f} s  {status_name(status.status):12s} to go {pose.distance_to(goal):5.2f} m, "
                    f"heading error {math.degrees(wrap(goal.yaw - pose.yaw)):+6.1f} deg{reached}  {status.text}".rstrip()
                )
            if status.status == NavigationStatus.TASK_COMPLETED:
                final_status = status
                break
            if status.status in FAILED:
                final_status = status
                print(f"  ! navigation: {status_name(status.status)} {status.text}".rstrip())
                break
            if self.monitor.localization_lost:
                self.cancel("localization lost")
                raise RuntimeError("localization lost while driving")
            if now - t0 > timeout:
                self.cancel(f"no result after {timeout:.0f} s")
                raise RuntimeError(f"the task did not finish within {timeout:.0f} s (--timeout)")
            time.sleep(0.1)
        self.task_running = False
        t_end = time.monotonic()
        if not self.wait_standstill(5.0):
            print("  ! the robot is still moving 5 s after the task ended")
        time.sleep(0.5)  # a few more samples at standstill

        samples = self.monitor.odom_since(t0)
        final = self.monitor.pose()
        path = sum(a.pose.distance_to(b.pose) for a, b in zip(samples, samples[1:]))
        return Result(
            reached=final_status.status == NavigationStatus.TASK_COMPLETED,
            final=final,
            position_error=final.distance_to(goal),
            heading_error=wrap(final.yaw - goal.yaw),
            path_length=path,
            duration=t_end - t0,
            peak_v=max((abs(s.v) for s in samples), default=0.0),
            status=status_name(final_status.status),
        )

    def report(self, result: Result | None, start: Pose, goal: Pose) -> bool:
        if result is None:
            return True  # skipped
        ok = (
            result.reached
            and result.position_error <= self.args.tolerance
            and abs(math.degrees(result.heading_error)) <= self.args.heading_tolerance
        )
        print(f"  navigation result: {result.status} after {result.duration:.1f} s")
        print(f"  final pose:  {result.final}")
        print(
            f"  error: {result.position_error * 100:.1f} cm (tolerance {self.args.tolerance * 100:.0f} cm), "
            f"heading {math.degrees(result.heading_error):+.1f} deg (tolerance {self.args.heading_tolerance:.0f} deg)"
        )
        print(
            f"  path {result.path_length:.2f} m for {start.distance_to(goal):.2f} m straight line, "
            f"peak speed {result.peak_v:.2f} m/s"
        )
        if not self.args.realtime and result.peak_v > self.args.speed * 1.2 + 0.02:
            print(f"  ! peak speed above the task speed {self.args.speed:.2f} m/s")
        self.heading_units_hint(result, goal)
        print(f"  => {'PASS' if ok else 'FAIL'}")
        return ok

    def heading_units_hint(self, result: Result, goal: Pose) -> None:
        """If the heading is off but matches the goal read in the other unit, say so."""
        if result.position_error > self.args.tolerance:
            return
        if abs(math.degrees(result.heading_error)) <= self.args.heading_tolerance:
            return
        if self.args.theta_radians:  # we sent radians; Navis read them as degrees?
            other_yaw = wrap(math.radians(goal.yaw))
            fix = "the default task_theta_in_degrees: true (drop --theta-radians)"
        else:  # we sent degrees; Navis read them as radians?
            other_yaw = wrap(math.degrees(goal.yaw))
            fix = "task_theta_in_degrees: false in config/navis.yaml (and try --theta-radians here)"
        if abs(math.degrees(wrap(result.final.yaw - other_yaw))) <= self.args.heading_tolerance:
            print(f"  ! the final heading matches the goal heading read in the OTHER unit; use {fix}")

    def run(self) -> int:
        ok = True
        try:
            self.preflight()
            self.ensure_navigation()
            if self.args.initial_pose is not None:
                x, y, heading = self.args.initial_pose
                self.set_initial_pose(Pose(x, y, wrap(math.radians(heading))))
            start = self.check_localization()
            goal = self.goal_from_args(start)
            self.check_goal(start, goal)
            ok = self.report(self.drive("goal", start, goal), start, goal)
            if not self.args.no_return:
                here = self.monitor.pose()
                ok = self.report(self.drive("return", here, start), here, start) and ok
            print(f"\nDone: {'all checks passed' if ok else 'some checks FAILED'}.")
            return 0 if ok else 1
        except Quit:
            print("\nQuit.")
            return 1
        except KeyboardInterrupt:
            print("\nInterrupted.")
            return 130
        except Exception as e:  # noqa: BLE001
            print(f"\nError: {e}")
            return 1
        finally:
            self.shutdown()

    def shutdown(self) -> None:
        if self.task_running:
            self.cancel("exiting")
        for map_name, task_name in self.temp_tasks:
            try:
                self.call(DeleteTask, "/navis/delete_task", DeleteTask.Request(map_name=map_name, task_name=task_name))
            except Exception as e:  # noqa: BLE001
                print(f"  ! could not delete temporary task {task_name!r}: {e}; delete it in the web UI")
        if self.started_navigation:
            print(f"Stopping navigation on {self.map_name!r} (started by this script).")
            try:
                self.navigation_input("/navis/nav_input", NavInput.Request.OP_STOP)
            except Exception as e:  # noqa: BLE001
                print(f"  ! could not stop navigation: {e}; stop it in the web UI")
        self.write_log()
        self.executor.shutdown()
        for node in (self.node, self.ws, self.http):
            node.destroy_node()
        rclpy.try_shutdown()

    def write_log(self) -> None:
        samples = self.monitor.odom_since(0.0)
        if not samples:
            return
        LOG_DIR.mkdir(exist_ok=True)
        path = LOG_DIR / time.strftime("waypoint_check_%Y%m%d_%H%M%S.csv")
        rows = [(s.t, "odom", s.pose.x, s.pose.y, s.pose.yaw, s.v, s.w, "", "") for s in samples]
        with self.monitor._lock:
            status = list(self.monitor.status)
        last = None
        for t, m in status:  # only changes, not every message
            if (m.status, m.text) != last:
                rows.append((t, "status", "", "", "", "", "", m.status, m.text))
                last = (m.status, m.text)
        rows.sort(key=lambda r: r[0])
        with path.open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "source", "x", "y", "yaw", "linear", "angular", "status", "text"])
            for t, *rest in rows:
                w.writerow([f"{t - self.t_start:.3f}", *rest])
        print(f"Log written to {path}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robot-ip", default="192.168.6.102")
    parser.add_argument("--http-port", type=int, default=8880)
    parser.add_argument("--ws-port", type=int, default=9090)
    parser.add_argument("--map", default="", help="map to navigate on (default: the map navigation is running on)")
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--goal", type=float, nargs=3, metavar=("X", "Y", "HEADING_DEG"), help="goal pose in the map")
    target.add_argument(
        "--relative",
        type=float,
        nargs=3,
        metavar=("FORWARD", "LEFT", "TURN_DEG"),
        help="goal relative to the robot's current pose (m, m, deg)",
    )
    parser.add_argument(
        "--initial-pose", type=float, nargs=3, metavar=("X", "Y", "HEADING_DEG"), help="re-localize the robot first"
    )
    parser.add_argument("--speed", type=float, default=0.3, help=f"task speed in m/s, 0.1 - {MAX_SPEED} (default 0.3)")
    parser.add_argument("--realtime", action="store_true", help="use a real-time task (Navis's speed, --speed ignored)")
    parser.add_argument("--avoid-obstacles", action="store_true", help="go around obstacles instead of stopping")
    parser.add_argument("--max-distance", type=float, default=5.0, help="refuse goals farther away (m, default 5)")
    parser.add_argument("--tolerance", type=float, default=0.3, help="position tolerance for PASS (m, default 0.3)")
    parser.add_argument("--heading-tolerance", type=float, default=10.0, help="heading tolerance for PASS (deg)")
    parser.add_argument("--timeout", type=float, default=0.0, help="give up after this many s (default from distance)")
    parser.add_argument("--no-return", action="store_true", help="do not offer to drive back to the start pose")
    parser.add_argument("--theta-radians", action="store_true", help="send task headings in radians (default degrees)")
    args = parser.parse_args()
    if not 0.1 <= args.speed <= MAX_SPEED:
        parser.error(f"use 0.1 <= --speed <= {MAX_SPEED}")
    if not 0 < args.max_distance <= 20.0:
        parser.error("use 0 < --max-distance <= 20")
    return WaypointCheck(args).run()


if __name__ == "__main__":
    sys.exit(main())
