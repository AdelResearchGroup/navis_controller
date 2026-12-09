"""Interactive low-speed motion check for the Navis bridge.

Run it standing next to the robot, with the e-stop and the RC transmitter in reach and several
metres of free space around the robot:

    pixi run motion-check --robot-ip 192.168.6.102

It runs its own navis_websocket bridge (with the low limits from config/motion_test.yaml) and asks
for confirmation before every motion. Each motion is a short pulse followed by an explicit stop,
measured with /odom_raw. Whatever happens (an error, Ctrl-C, "q"), it disables velocity forwarding,
which sends a stop, before exiting.

Steps:
  1. turn left in place at --angular rad/s for --duration s (also finds the topic Navis listens on:
     /cmd_vel, or /run_management/virtual_joy if /cmd_vel does nothing)
  2. turn right back
  3. bridge timeout: the command stream stops without a stop command; the bridge must stop the robot
  4. forward at --linear m/s for --duration s
  5. backward
  6. (optional) Navis's own behaviour when commands just stop, with the bridge timeout switched off

Each step prints odometry (/odom_raw), chassis feedback (robot_status) and the IMU gyro (an
independent check of the real rotation), and when the motion started and ended. All samples and commands are written to log/motion_check_<time>.csv on exit.
Use --topic to skip the topic search, --rate to change the command rate (default 20 Hz).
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
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from navis_msgs.msg import RobotStatus, SlamStatus
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import BatteryState, Imu
from std_srvs.srv import SetBool

from navis_controller.navis_websocket import NavisWebsocketClient

CONFIG_DIR = Path(__file__).resolve().parent.parent / "config"
LOG_DIR = Path(__file__).resolve().parent.parent / "log"
CMD_VEL_TOPIC = "/cmd_vel"
JOY_TOPIC = "/run_management/virtual_joy"
SETTLE_S = 1.5  # observation time after the stop command
STOPPED_LIN = 0.01  # m/s
STOPPED_ANG = 0.01  # rad/s
MAX_LINEAR = 0.2  # hard limits for this script, independent of the bridge parameters
MAX_ANGULAR = 0.3
MOVING_LIN = 0.02  # m/s: counts as "moving" for the motion window
MOVING_ANG = 0.02  # rad/s
TOPICS = {"auto": None, "cmd_vel": "/cmd_vel", "virtual_joy": "/run_management/virtual_joy"}


class Quit(Exception):
    pass


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class Sample:
    t: float
    x: float
    y: float
    yaw: float
    vx: float
    wz: float


@dataclass
class StatusSample:
    t: float
    v: float  # chassis-reported linear velocity
    w: float  # chassis-reported angular velocity


@dataclass
class ImuSample:
    t: float
    wz: float  # gyro rate around z (rad/s): independent of the track feedback


@dataclass
class Result:
    distance: float  # m, signed along the start heading
    turned: float  # rad
    peak_v: float  # odometry
    peak_w: float
    status_peak_v: float  # chassis feedback (robot_status)
    status_peak_w: float
    imu_turned: float | None  # rad, gyro integrated over the step
    imu_peak_w: float
    window: tuple[float, float] | None  # odometry shows motion from/to (s after the first command)
    stop_delay: float | None  # s from the stop command (or last command) until odometry shows standstill
    samples: int

    @property
    def moved(self) -> bool:
        imu_turned = self.imu_turned is not None and abs(self.imu_turned) > math.radians(1.0)
        return abs(self.distance) > 0.02 or abs(self.turned) > math.radians(1.0) or imu_turned

    @property
    def twitched(self) -> bool:
        """Some velocity was measured, but the robot did not really move."""
        lin = max(self.peak_v, self.status_peak_v)
        ang = max(self.peak_w, self.status_peak_w)
        return not self.moved and (lin > MOVING_LIN or ang > MOVING_ANG)


class Monitor:
    """Collects /odom_raw, robot status, battery and slam status from the bridge."""

    def __init__(self, node):
        self._lock = threading.Lock()
        self.odom: list[Sample] = []
        self.status_log: list[StatusSample] = []
        self.imu: list[ImuSample] = []
        self.status: RobotStatus | None = None
        self.battery: BatteryState | None = None
        self.slam: SlamStatus | None = None
        node.create_subscription(Odometry, "/navis/odom_raw", self._on_odom, 50)
        node.create_subscription(RobotStatus, "/navis/interface_management/robot_status", self._on_status, 10)
        node.create_subscription(BatteryState, "/navis/interface_management/BMS_status", self._on_battery, 10)
        node.create_subscription(SlamStatus, "/navis/slam_status", self._on_slam, 10)
        node.create_subscription(Imu, "/navis/imu/data", self._on_imu, 200)

    def _on_odom(self, m: Odometry) -> None:
        p, t = m.pose.pose, m.twist.twist
        s = Sample(time.monotonic(), p.position.x, p.position.y, yaw_of(p.orientation), t.linear.x, t.angular.z)
        with self._lock:
            self.odom.append(s)

    def _on_status(self, m: RobotStatus) -> None:
        self.status = m
        with self._lock:
            self.status_log.append(StatusSample(time.monotonic(), m.linear_velocity, m.angular_velocity))

    def _on_imu(self, m: Imu) -> None:
        with self._lock:
            self.imu.append(ImuSample(time.monotonic(), m.angular_velocity.z))

    def _on_battery(self, m: BatteryState) -> None:
        self.battery = m

    def _on_slam(self, m: SlamStatus) -> None:
        self.slam = m

    def since(self, t0: float) -> list[Sample]:
        with self._lock:
            return [s for s in self.odom if s.t >= t0]

    def status_since(self, t0: float) -> list[StatusSample]:
        with self._lock:
            return [s for s in self.status_log if s.t >= t0]

    def imu_since(self, t0: float) -> list[ImuSample]:
        with self._lock:
            return [s for s in self.imu if s.t >= t0]

    def standing_still(self, window: float = 0.5) -> bool:
        recent = self.since(time.monotonic() - window)
        return bool(recent) and all(abs(s.vx) < STOPPED_LIN and abs(s.wz) < STOPPED_ANG for s in recent)


class MotionCheck:
    def __init__(self, args):
        self.args = args
        self.step = "preflight"
        self.commands: list[tuple[float, str, float, float]] = []  # (t, step, linear, angular)
        self.t_start = time.monotonic()

        params = ["--ros-args"]
        for name in ("navis.yaml", "motion_test.yaml"):
            params += ["--params-file", str(CONFIG_DIR / name)]
        rclpy.init(args=params, signal_handler_options=SignalHandlerOptions.NO)  # Ctrl-C -> KeyboardInterrupt
        self.bridge = NavisWebsocketClient(
            parameter_overrides=[Parameter("ws_url", value=f"ws://{args.robot_ip}:{args.ws_port}")]
        )
        self.node = rclpy.create_node("navis_motion_check")
        self.monitor = Monitor(self.node)
        self.topic = self.bridge.get_parameter("cmd_vel_topic").value  # from config/navis.yaml
        self.pub = self.node.create_publisher(Twist, "/navis/cmd_vel", 10)
        self.enable_client = self.node.create_client(SetBool, "/navis/enable_cmd_vel")
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.bridge)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    # ------------------------------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------------------------------

    @staticmethod
    def wait_for(condition, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if condition():
                return True
            time.sleep(0.05)
        return bool(condition())

    @staticmethod
    def ask(question: str) -> bool:
        """y = go, s/n = skip, q = quit."""
        while True:
            answer = (
                input(f"\n{question} [y]es / [s]kip / [q]uit: ").strip().lstrip("\ufeff").lower()
            )  # BOM from piped input
            if answer in ("y", "yes"):
                return True
            if answer in ("s", "skip", "n", "no"):
                return False
            if answer in ("q", "quit"):
                raise Quit

    def set_enabled(self, enabled: bool) -> None:
        future = self.enable_client.call_async(SetBool.Request(data=enabled))
        if not self.wait_for(future.done, 5.0) or not future.result().success:
            raise RuntimeError(f"navis/enable_cmd_vel({enabled}) failed")

    def set_bridge_params(self, **values) -> None:
        results = self.bridge.set_parameters([Parameter(k, value=v) for k, v in values.items()])
        failed = [r.reason for r in results if not r.successful]
        if failed:
            raise RuntimeError(f"could not set {values}: {failed}")

    def publish(self, lin: float, ang: float) -> None:
        twist = Twist()
        twist.linear.x = float(lin)
        twist.angular.z = float(ang)
        self.pub.publish(twist)
        self.commands.append((time.monotonic(), self.step, float(lin), float(ang)))

    def stream(self, lin: float, ang: float, duration: float) -> None:
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self.publish(lin, ang)
            time.sleep(1.0 / self.args.rate)

    def measure(self, t0: float, t_stop: float) -> Result | None:
        samples = self.monitor.since(t0 - 0.2)
        if len(samples) < 2:
            return None
        first, last = samples[0], samples[-1]
        dx, dy = last.x - first.x, last.y - first.y
        distance = dx * math.cos(first.yaw) + dy * math.sin(first.yaw)
        stop_delay = None
        for s in samples:
            if s.t >= t_stop and abs(s.vx) < STOPPED_LIN and abs(s.wz) < STOPPED_ANG:
                stop_delay = s.t - t_stop
                break
        moving = [s.t - t0 for s in samples if abs(s.vx) > MOVING_LIN or abs(s.wz) > MOVING_ANG]
        status = self.monitor.status_since(t0 - 0.2)
        imu = self.monitor.imu_since(t0 - 0.2)
        imu_turned = None
        if len(imu) >= 2:
            imu_turned = sum(a.wz * (b.t - a.t) for a, b in zip(imu, imu[1:]))
        return Result(
            distance=distance,
            turned=wrap(last.yaw - first.yaw),
            peak_v=max(abs(s.vx) for s in samples),
            peak_w=max(abs(s.wz) for s in samples),
            status_peak_v=max((abs(s.v) for s in status), default=0.0),
            status_peak_w=max((abs(s.w) for s in status), default=0.0),
            imu_turned=imu_turned,
            imu_peak_w=max((abs(s.wz) for s in imu), default=0.0),
            window=(moving[0], moving[-1]) if moving else None,
            stop_delay=stop_delay,
            samples=len(samples),
        )

    @staticmethod
    def print_result(
        r: Result | None, lin: float, ang: float, duration: float, after: str = "the stop command"
    ) -> None:
        if r is None:
            print("  ! no /odom_raw samples during the motion: cannot measure")
            return
        print(
            f"  commanded: {lin:+.2f} m/s, {ang:+.2f} rad/s for {duration:.1f} s "
            f"(expected about {lin * duration:+.3f} m, {math.degrees(ang * duration):+.1f} deg)"
        )
        print(
            f"  measured:  {r.distance:+.3f} m, {math.degrees(r.turned):+.1f} deg, "
            f"peak {r.peak_v:.3f} m/s / {r.peak_w:.3f} rad/s ({r.samples} odom samples)"
        )
        print(f"  chassis (robot_status) peak: {r.status_peak_v:.3f} m/s / {r.status_peak_w:.3f} rad/s")
        if r.imu_turned is None:
            print("  IMU: no /imu/data samples")
        else:
            print(f"  IMU (gyro): turned {math.degrees(r.imu_turned):+.1f} deg, peak {r.imu_peak_w:.3f} rad/s")
            odom_deg, imu_deg = math.degrees(r.turned), math.degrees(r.imu_turned)
            if abs(imu_deg) > 2.0 and abs(odom_deg) < abs(imu_deg) / 3:
                print("  ! the IMU saw a turn that odometry does not show")
            if abs(odom_deg) > 2.0 and abs(imu_deg) < abs(odom_deg) / 3:
                print("  ! odometry shows a turn that the IMU did not see")
        if r.window is not None:
            print(
                f"  odometry shows motion from {r.window[0]:.2f} s to {r.window[1]:.2f} s "
                f"after the first command (commands sent for {duration:.1f} s)"
            )
        if r.stop_delay is None:
            print(f"  ! odometry did not show standstill within {SETTLE_S:.1f} s after {after}")
        else:
            print(f"  standstill {r.stop_delay:.2f} s after {after}")
        if r.moved and ((lin and r.distance * lin < 0) or (ang and r.turned * ang < 0)):
            print("  ! moved in the OPPOSITE direction to the command")
        if r.twitched:
            print("  ! velocity was measured, but the robot barely moved (started and stopped again?)")

    def pulse(self, lin: float, ang: float, duration: float) -> Result | None:
        t0 = time.monotonic()
        self.stream(lin, ang, duration)
        self.publish(0.0, 0.0)  # explicit stop
        t_stop = time.monotonic()
        time.sleep(SETTLE_S)
        result = self.measure(t0, t_stop)
        self.print_result(result, lin, ang, duration)
        return result

    def require_standstill(self) -> None:
        if not self.wait_for(self.monitor.standing_still, 3.0):
            raise RuntimeError("the robot is not standing still according to /odom_raw; stopping here")

    # ------------------------------------------------------------------------------------------
    # Steps
    # ------------------------------------------------------------------------------------------

    def preflight(self) -> None:
        print(f"Connecting to ws://{self.args.robot_ip}:{self.args.ws_port} ...")
        if not self.wait_for(lambda: self.bridge._ws is not None, 10.0):
            raise RuntimeError("no websocket connection to Navis")
        if not self.wait_for(lambda: self.monitor.since(0.0) and self.monitor.status is not None, 5.0):
            raise RuntimeError("no /odom_raw or robot_status from Navis; cannot measure motion")
        if not self.wait_for(lambda: self.enable_client.service_is_ready(), 5.0):
            raise RuntimeError("navis/enable_cmd_vel service not available")

        st, bat, slam = self.monitor.status, self.monitor.battery, self.monitor.slam
        print("\nRobot state:")
        print(f"  control_mode={st.control_mode} (1 = idle/command, 3 = RC joystick)  base_state={st.base_state}")
        print(f"  fault_code={st.fault_code}  velocity={st.linear_velocity:.3f} m/s, {st.angular_velocity:.3f} rad/s")
        if bat is not None:
            print(f"  battery {bat.percentage * 100:.0f} %  {bat.voltage:.1f} V")
        if slam is not None:
            print(f"  navigation running: {slam.navigation.state} {slam.navigation.name}")
        limits = (
            self.bridge.get_parameter("max_linear_speed").value,
            self.bridge.get_parameter("max_angular_speed").value,
            self.bridge.get_parameter("cmd_vel_timeout").value,
        )
        print("  bridge limits: {:.2f} m/s, {:.2f} rad/s, timeout {:.2f} s".format(*limits))

        if st.fault_code != 0 and not self.ask(f"fault_code is {st.fault_code}. Continue anyway?"):
            raise Quit
        if st.control_mode == RobotStatus.CONTROL_MODE_JOYSTICK:
            print("  ! the RC joystick is in control; Navis will probably ignore velocity commands")
        if slam is not None and slam.navigation.state:
            print("  ! navigation is running; a running task could also move the robot")
        self.require_standstill()

        print(
            "\nBefore each motion: clear area, e-stop and RC transmitter in reach. "
            f"Pulses are {self.args.duration:.1f} s at {self.args.linear:.2f} m/s or {self.args.angular:.2f} rad/s."
        )
        self.set_enabled(True)

    def step_find_topic(self) -> bool:
        self.step = "1 turn left"
        a, d = self.args.angular, self.args.duration
        chosen = TOPICS[self.args.topic]
        others = [t for t in (JOY_TOPIC, CMD_VEL_TOPIC) if t != self.topic]
        for topic in (chosen,) if chosen else (self.topic, *others):  # configured topic first
            if topic != self.topic:
                self.set_enabled(False)
                self.set_bridge_params(cmd_vel_topic=topic)
                self.set_enabled(True)
                self.topic = topic
            question = f"Step 1: turn LEFT in place ({math.degrees(a * d):.0f} deg) using Navis topic {topic}?"
            if not self.ask(question):
                return False
            result = self.pulse(0.0, a, d)
            self.require_standstill()
            if result is not None and result.moved:
                print(f"  => Navis moves the base on {topic}")
                return True
            print(f"  => no real motion on {topic}")
        print(
            "  => the base did not move; check control_mode, faults, the e-stop, or try a larger --angular/--duration"
        )
        return False

    def step_turn_back(self) -> None:
        self.step = "2 turn right"
        if self.ask(
            f"Step 2: turn RIGHT in place back ({math.degrees(self.args.angular * self.args.duration):.0f} deg)?"
        ):
            self.pulse(0.0, -self.args.angular, self.args.duration)
            self.require_standstill()

    def step_bridge_timeout(self) -> None:
        self.step = "3 bridge timeout"
        timeout = self.bridge.get_parameter("cmd_vel_timeout").value
        if timeout <= 0.0:
            print("Step 3 skipped: cmd_vel_timeout is 0")
            return
        if not self.ask(
            f"Step 3: turn LEFT, then stop sending (no stop command); bridge should stop after {timeout:.1f} s?"
        ):
            return
        t0 = time.monotonic()
        self.stream(0.0, self.args.angular, 0.6)
        t_last = time.monotonic()  # no stop command from here on
        time.sleep(timeout + SETTLE_S)
        result = self.measure(t0, t_last)
        self.publish(0.0, 0.0)  # safety net
        self.print_result(result, 0.0, self.args.angular, 0.6, after="the last command")
        if result is not None and result.stop_delay is not None:
            print(
                f"  => robot stopped {result.stop_delay:.2f} s after the last command (bridge timeout {timeout:.1f} s)"
            )
        self.require_standstill()

    def step_straight(self, direction: int) -> None:
        name = "FORWARD" if direction > 0 else "BACKWARD"
        self.step = f"{4 if direction > 0 else 5} {name.lower()}"
        lin, d = direction * self.args.linear, self.args.duration
        if self.ask(f"Step {4 if direction > 0 else 5}: drive {name} about {abs(lin * d) * 100:.0f} cm?"):
            self.pulse(lin, 0.0, d)
            self.require_standstill()

    def step_navis_timeout(self) -> None:
        self.step = "6 navis timeout"
        print(
            "\nStep 6 (optional): what Navis does by itself when commands stop arriving. The bridge timeout is"
            " switched off; the robot turns LEFT and the script watches for up to 3 s before sending a stop."
        )
        if not self.ask("Step 6: run it?"):
            return
        timeout = self.bridge.get_parameter("cmd_vel_timeout").value
        self.set_bridge_params(cmd_vel_timeout=0.0)
        try:
            t0 = time.monotonic()
            self.stream(0.0, self.args.angular, 0.6)
            t_last = time.monotonic()
            self.wait_for(lambda: self.monitor.standing_still(0.3) and time.monotonic() - t_last > 0.3, 3.0)
        finally:
            self.publish(0.0, 0.0)
            self.set_bridge_params(cmd_vel_timeout=timeout)
        time.sleep(SETTLE_S)
        result = self.measure(t0, t_last)
        self.print_result(result, 0.0, self.args.angular, 0.6, after="the last command")
        if result is not None:
            if result.stop_delay is not None and result.stop_delay < 2.9:
                print(f"  => Navis stopped by itself {result.stop_delay:.2f} s after the last command")
            else:
                print("  => Navis kept moving without commands; it has no (short) timeout of its own")
        self.require_standstill()

    def run(self) -> int:
        try:
            self.preflight()
            if not self.step_find_topic():
                return 1
            self.step_turn_back()
            self.step_bridge_timeout()
            self.step_straight(+1)
            self.step_straight(-1)
            self.step_navis_timeout()
            print(f"\nDone. Navis moves the base on {self.topic}.")
            if self.topic != CMD_VEL_TOPIC:
                print(f"Set cmd_vel_topic: {self.topic} in config/navis.yaml.")
            return 0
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
        print("Stopping: disabling velocity forwarding (sends a stop).")
        try:
            self.bridge.set_parameters([Parameter("cmd_vel_enabled", value=False)])  # sends a stop
        except Exception as e:  # noqa: BLE001
            print(f"  ! {e}")
        self.executor.shutdown()
        self.bridge.destroy_node()  # sends another stop before closing the connection
        self.node.destroy_node()
        rclpy.try_shutdown()
        self.write_log()

    def write_log(self) -> None:
        """All odometry, chassis feedback and commands of this run, for later analysis."""
        if not self.commands:
            return
        LOG_DIR.mkdir(exist_ok=True)
        path = LOG_DIR / time.strftime("motion_check_%Y%m%d_%H%M%S.csv")
        rows = [(t, "cmd", step, "", "", "", lin, ang) for t, step, lin, ang in self.commands]
        rows += [(s.t, "odom", "", s.x, s.y, s.yaw, s.vx, s.wz) for s in self.monitor.since(0.0)]
        rows += [(s.t, "status", "", "", "", "", s.v, s.w) for s in self.monitor.status_since(0.0)]
        rows += [(s.t, "imu", "", "", "", "", "", s.wz) for s in self.monitor.imu_since(0.0)]
        rows.sort(key=lambda r: r[0])
        with path.open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "source", "step", "x", "y", "yaw", "linear", "angular"])
            for t, *rest in rows:
                w.writerow([f"{t - self.t_start:.3f}", *rest])
        print(f"Log written to {path}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robot-ip", default="192.168.6.102")
    parser.add_argument("--ws-port", type=int, default=9090)
    parser.add_argument("--linear", type=float, default=0.15, help=f"m/s, at most {MAX_LINEAR}")
    parser.add_argument("--angular", type=float, default=0.2, help=f"rad/s, at most {MAX_ANGULAR}")
    parser.add_argument("--duration", type=float, default=1.0, help="pulse length in s, at most 2")
    parser.add_argument("--rate", type=float, default=20.0, help="command rate during a pulse in Hz (default 20)")
    parser.add_argument(
        "--topic",
        choices=sorted(TOPICS),
        default="auto",
        help="Navis topic for velocity commands; auto tries cmd_vel_topic from config/navis.yaml first, then the other",
    )
    args = parser.parse_args()
    if not (0 < args.linear <= MAX_LINEAR and 0 < args.angular <= MAX_ANGULAR and 0 < args.duration <= 2.0):
        parser.error(f"use 0 < --linear <= {MAX_LINEAR}, 0 < --angular <= {MAX_ANGULAR}, 0 < --duration <= 2")
    if not 5.0 <= args.rate <= 50.0:
        parser.error("use 5 <= --rate <= 50")
    return MotionCheck(args).run()


if __name__ == "__main__":
    sys.exit(main())
