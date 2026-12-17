"""Map edit check: find out what the map editor needs to know about Navis map files and map reloading.

The base never moves: this script sends no tasks and no velocity commands. Run it while connected to
the robot, then send back log/map_edit_check_<time>/report.md:

    pixi run map-edit-check --robot-ip 192.168.6.102 --map office
    pixi run map-edit-check --robot-ip 192.168.6.102 --map office --stages inspect export   # read-only

It runs its own navis_http and navis_websocket bridges and goes through five stages. Stages 3 to 5
ask before they change anything on the robot:

  1. inspect (read-only): software versions, maps, the topics and services Navis has (through
     rosapi, if Navis runs it) and the occupancy grids it publishes
  2. export (read-only): exports --map and reports the ZIP layout, the .yaml files, where the map
     name appears, the PNG pixel values and their meaning, and checks the pixel <-> map conversion
  3. import (creates the test map <map>_editcheck, never touches --map): uploads a renamed copy and
     checks that it appears under the new name and comes back unchanged, re-imports it over itself,
     and renames it and back
  4. areas (navigation restarts on the test map; the base does not move): sets a blocked square with
     Navis's /map_layer/set_areas while navigating and checks how soon it is in the costmaps, whether
     the planner (make_plan, which only plans) goes around it, whether it survives a navigation
     restart and whether an empty list removes it
  5. reload (navigation restarts on the test map; the base does not move): draws an occupied marker
     square into the test map's PNG, re-uploads it while navigating, then tries the set_map and
     change_map hot swaps and a full navigation restart. After each one it checks whether the
     marker shows up in Navis's occupancy grids and how far it is inflated, and how relocalization
     goes with and without the saved pose as a seed. Afterwards it offers to restart navigation on
     the map that was running before and to delete the test map.

Everything goes to log/map_edit_check_<time>/: report.md, the ZIPs, the PNGs and grid snapshots.
"""

import argparse
import io
import math
import re
import sys
import threading
import time
import zipfile
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from navis_msgs.msg import NavigationStatus, SlamStatus
from navis_msgs.srv import (
    DeleteMap,
    ExportMap,
    GetMapImage,
    GetMapInfo,
    GetMapList,
    GetVersions,
    ImportMap,
    MapToPixel,
    NavInput,
    PixelToMap,
    RenameMap,
)
from PIL import Image, ImageDraw
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool

from navis_controller.navis_http import NavisHTTPClient
from navis_controller.navis_websocket import NavisError, NavisWebsocketClient

CONFIG_DIR = Path(__file__).resolve().parent.parent / "config"
LOG_DIR = Path(__file__).resolve().parent.parent / "log"
STAGES = ("inspect", "export", "import", "areas", "reload")
NAVIGATION_START_TIMEOUT = 120.0  # s, starting navigation loads the 3D map
NAVIGATION_STOP_TIMEOUT = 60.0
LOCALIZATION_TIMEOUT = 30.0
TRANSFER_TIMEOUT = 180.0  # s, map ZIP export / import
HOT_SWAP_SETTLE = 8.0  # s to wait after set_map / change_map before looking at the grids
INTERESTING = re.compile(
    r"map|costmap|grid|obstacle|wall|forbid|prohibit|zone|area|virtual|layer|clear|reload|load|keepout|filter|mask",
    re.IGNORECASE,
)
GRID_TYPE = "nav_msgs/OccupancyGrid"


class Quit(Exception):
    pass


# ----------------------------------------------------------------------------------------------
# Geometry
# ----------------------------------------------------------------------------------------------


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class Pose:
    x: float
    y: float
    yaw: float

    def __str__(self) -> str:
        return f"({self.x:+.3f}, {self.y:+.3f}) m, heading {math.degrees(self.yaw):+.1f} deg"

    def error_to(self, other: "Pose") -> str:
        d = math.hypot(other.x - self.x, other.y - self.y)
        return f"{d:.3f} m, {abs(math.degrees(wrap(other.yaw - self.yaw))):.1f} deg"


@dataclass
class Box:
    """Axis-aligned rectangle in the map frame (m)."""

    x0: float
    y0: float
    x1: float
    y1: float

    def __str__(self) -> str:
        return f"x {self.x0:.2f} .. {self.x1:.2f} m, y {self.y0:.2f} .. {self.y1:.2f} m"


# ----------------------------------------------------------------------------------------------
# Map ZIP and PNG helpers (no ROS)
# ----------------------------------------------------------------------------------------------


def is_text(data: bytes) -> bool:
    if len(data) > 2_000_000 or b"\x00" in data[:8192]:
        return False
    try:
        data.decode("utf-8")
        return True
    except UnicodeDecodeError:
        return False


def name_pattern(name: str) -> re.Pattern:
    """The map name as a whole token: not preceded or followed by a letter or digit."""
    return re.compile(rf"(?<![A-Za-z0-9]){re.escape(name)}(?![A-Za-z0-9])")


def rebuild_zip(data: bytes, transform) -> bytes:
    """Copy a ZIP, keeping entry order, compression and timestamps. transform(name, content) ->
    (new_name, new_content)."""
    src = zipfile.ZipFile(io.BytesIO(data))
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as dst:
        for info in src.infolist():
            name, content = transform(info.filename, src.read(info))
            out = zipfile.ZipInfo(name, date_time=info.date_time)
            out.compress_type = info.compress_type
            out.external_attr = info.external_attr
            out.create_system = info.create_system
            dst.writestr(out, content)
    return buf.getvalue()


def rename_zip(data: bytes, old: str, new: str) -> tuple[bytes, list[str]]:
    """Replace the map name in entry paths and text entries."""
    pattern = name_pattern(old)
    changes = []

    def transform(name: str, content: bytes) -> tuple[str, bytes]:
        new_name = pattern.sub(new, name)
        if new_name != name:
            changes.append(f"entry `{name}` -> `{new_name}`")
        if not name.endswith("/") and is_text(content):
            text = content.decode("utf-8")
            n = len(pattern.findall(text))
            if n:
                content = pattern.sub(new, text).encode("utf-8")
                changes.append(f"{n} occurrence(s) inside `{name}`")
        return new_name, content

    return rebuild_zip(data, transform), changes


def replace_entry(data: bytes, entry: str, content: bytes) -> bytes:
    return rebuild_zip(data, lambda name, old: (name, content if name == entry else old))


@dataclass
class MapPackage:
    entries: list[tuple[str, int]]  # name, size
    yaml_entry: str = ""
    meta: dict = field(default_factory=dict)  # the map .yaml (image, resolution, origin, ...)
    png_entry: str = ""
    png: bytes = b""


def read_package(data: bytes) -> MapPackage:
    z = zipfile.ZipFile(io.BytesIO(data))
    pkg = MapPackage(entries=[(i.filename, i.file_size) for i in z.infolist()])
    for info in z.infolist():
        if info.filename.lower().endswith((".yaml", ".yml")):
            try:
                doc = yaml.safe_load(z.read(info))
            except yaml.YAMLError:
                continue
            if isinstance(doc, dict) and "image" in doc and "resolution" in doc:
                pkg.yaml_entry, pkg.meta = info.filename, doc
                break
    pngs = [n for n, _ in pkg.entries if n.lower().endswith(".png")]
    if pkg.meta:
        image = str(pkg.meta["image"])
        folder = pkg.yaml_entry.rpartition("/")[0]
        for candidate in (f"{folder}/{image}" if folder else image, image):
            if candidate in pngs:
                pkg.png_entry = candidate
                break
        if not pkg.png_entry:  # absolute path on the robot: match by file name
            matches = [n for n in pngs if n.rpartition("/")[2] == image.rpartition("/")[2]]
            pkg.png_entry = matches[0] if matches else ""
    if not pkg.png_entry and len(pngs) == 1:
        pkg.png_entry = pngs[0]
    if pkg.png_entry:
        pkg.png = z.read(pkg.png_entry)
    return pkg


def occupancy_classes(meta: dict) -> tuple[Callable[[int], str], str]:
    """Function from grey value (0-255) to 'occupied' / 'free' / 'unknown', using the map_server
    rules and the thresholds from the map .yaml (ROS defaults if missing)."""
    negate = int(meta.get("negate", 0) or 0)
    occ = float(meta.get("occupied_thresh", 0.65))
    free = float(meta.get("free_thresh", 0.196))
    mode = str(meta.get("mode", "trinary"))

    def classify(v: int) -> str:
        p = v / 255.0 if negate else (255 - v) / 255.0
        if p > occ:
            return "occupied"
        if p < free:
            return "free"
        return "unknown"

    return classify, f"negate={negate}, occupied_thresh={occ}, free_thresh={free}, mode={mode}"


def class_masks(grey: np.ndarray, classify) -> dict[str, np.ndarray]:
    lut = np.array([classify(v) for v in range(256)])
    labels = lut[grey]
    return {c: labels == c for c in ("occupied", "free", "unknown")}


def pick_marker(free: np.ndarray, size: int, margin: int, robot: tuple[float, float] | None, res: float, near=3.0):
    """Top-left (row, col) of a size x size pixel square that has `margin` free pixels all around,
    preferably about `near` m from the robot (2-8 m), or None."""
    w = size + 2 * margin
    h_img, w_img = free.shape
    if w >= min(h_img, w_img):
        return None
    blocked = np.zeros((h_img + 1, w_img + 1), dtype=np.int64)
    blocked[1:, 1:] = (~free).astype(np.int64).cumsum(0).cumsum(1)
    sums = blocked[w:, w:] - blocked[:-w, w:] - blocked[w:, :-w] + blocked[:-w, :-w]
    rows, cols = np.nonzero(sums == 0)
    if len(rows) == 0:
        return None
    centre_r, centre_c = rows + w / 2, cols + w / 2
    if robot is not None:
        d = np.hypot(centre_r - robot[0], centre_c - robot[1]) * res
        ok = (d >= 2.0) & (d <= 8.0)
        if not ok.any():
            return None
        i = np.flatnonzero(ok)[np.argmin(np.abs(d[ok] - near))]
    else:
        i = len(rows) // 2
    return int(rows[i]) + margin, int(cols[i]) + margin


def occupied_fill(img: Image.Image, grey: np.ndarray, occupied: np.ndarray, negate: bool):
    """A pixel value in the image's own mode that reads as occupied: copied from the darkest
    occupied pixel (brightest with negate), so the PNG's mode and palette stay as they are."""
    if occupied.any():
        values = np.where(occupied, grey, 0 if negate else 255)
        r, c = np.unravel_index(np.argmax(values) if negate else np.argmin(values), grey.shape)
        return img.getpixel((int(c), int(r)))
    v = 255 if negate else 0
    return {"L": v, "LA": (v, 255), "RGB": (v, v, v), "RGBA": (v, v, v, 255), "I": v, "I;16": v}.get(img.mode, v)


def render_png(img: Image.Image) -> bytes:
    buf = io.BytesIO()
    params = {k: img.info[k] for k in ("transparency", "dpi", "gamma") if k in img.info}
    img.save(buf, format="PNG", **params)
    return buf.getvalue()


# ----------------------------------------------------------------------------------------------
# Occupancy grids streamed by Navis
# ----------------------------------------------------------------------------------------------


@dataclass
class Grid:
    topic: str
    resolution: float
    width: int
    height: int
    ox: float
    oy: float
    oyaw: float
    frame: str
    data: np.ndarray  # (height, width), row 0 at origin y, -1 unknown, 0-100

    @staticmethod
    def from_msg(topic: str, msg: dict) -> "Grid":
        info = msg.get("info") or {}
        origin = info.get("origin") or {}
        p, q = origin.get("position") or {}, origin.get("orientation") or {}
        yaw = math.atan2(2.0 * (q.get("w", 1) * q.get("z", 0)), 1.0 - 2.0 * q.get("z", 0) ** 2)
        w, h = int(info.get("width", 0)), int(info.get("height", 0))
        raw = msg.get("data")
        if isinstance(raw, str):  # rosbridge may send arrays of bytes as base64
            import base64

            values = np.frombuffer(base64.b64decode(raw), dtype=np.int8).astype(np.int16)
        else:
            values = np.asarray(raw or [], dtype=np.int16)
        if values.size != w * h:
            raise ValueError(f"{topic}: {values.size} cells for {w} x {h}")
        frame = str((msg.get("header") or {}).get("frame_id", "")).lstrip("/")
        return Grid(
            topic,
            float(info.get("resolution", 0)),
            w,
            h,
            p.get("x", 0.0),
            p.get("y", 0.0),
            yaw,
            frame,
            values.reshape(h, w),
        )

    def describe(self) -> str:
        values, counts = np.unique(self.data, return_counts=True)
        top = sorted(zip(counts, values), reverse=True)[:6]
        hist = ", ".join(f"{v}: {c}" for c, v in top)
        return (
            f"`{self.topic}` frame `{self.frame}`: {self.width} x {self.height} cells at {self.resolution:.3f} m, "
            f"origin ({self.ox:.3f}, {self.oy:.3f}) yaw {math.degrees(self.oyaw):.1f} deg; most common values {hist}"
        )

    def same_geometry(self, other: "Grid") -> bool:
        return (
            (self.width, self.height) == (other.width, other.height)
            and abs(self.ox - other.ox) < 1e-6
            and abs(self.oy - other.oy) < 1e-6
        )

    def cell_range(self, box: Box) -> tuple[int, int, int, int]:
        c0 = max(0, math.floor((box.x0 - self.ox) / self.resolution))
        c1 = min(self.width, math.ceil((box.x1 - self.ox) / self.resolution))
        r0 = max(0, math.floor((box.y0 - self.oy) / self.resolution))
        r1 = min(self.height, math.ceil((box.y1 - self.oy) / self.resolution))
        return r0, r1, c0, c1

    def save_png(self, path: Path) -> None:
        img = np.where(self.data < 0, 205, 255 - np.clip(self.data, 0, 100) * 255 // 100).astype(np.uint8)
        Image.fromarray(np.flipud(img), mode="L").save(path)


def marker_report(before: Grid | None, after: Grid, box: Box) -> list[str]:
    """Is the marker in the grid, and how far does the cost around it reach (inflation)?"""
    if abs(after.oyaw) > 1e-3:
        return [f"grid origin is rotated ({math.degrees(after.oyaw):.1f} deg); not analysed"]
    r0, r1, c0, c1 = after.cell_range(box)
    if r0 >= r1 or c0 >= c1:
        return ["the marker is outside this grid"]
    inside = after.data[r0:r1, c0:c1]
    lines = [
        f"inside the marker: {inside.size} cells, {(inside == 100).sum()} at 100 (lethal), "
        f"{(inside >= 50).sum()} >= 50, {(inside < 0).sum()} unknown, values {sorted(set(inside.ravel().tolist()))[:12]}"
    ]
    if before is not None and before.same_geometry(after):
        was = before.data[r0:r1, c0:c1]
        lines.append(
            f"before the edit the same cells were: {(was == 100).sum()} at 100, values {sorted(set(was.ravel().tolist()))[:12]}"
        )
        new_cost = (after.data > 0) & ~(before.data > 0)
    else:
        if before is not None:
            lines.append("grid geometry changed since the baseline; inflation measured on the new grid alone")
        new_cost = after.data > 0
    # Distance of every cost cell near the marker to the marker's edge.
    pad = int(math.ceil(2.0 / after.resolution))
    rr0, rr1 = max(0, r0 - pad), min(after.height, r1 + pad)
    cc0, cc1 = max(0, c0 - pad), min(after.width, c1 + pad)
    rows, cols = np.nonzero(new_cost[rr0:rr1, cc0:cc1])
    if len(rows) == 0:
        lines.append("no new cost around the marker")
        return lines
    rows, cols = rows + rr0, cols + cc0
    dr = np.maximum(np.maximum(r0 - rows, rows - (r1 - 1)), 0)
    dc = np.maximum(np.maximum(c0 - cols, cols - (c1 - 1)), 0)
    dist = np.hypot(dr, dc) * after.resolution
    outside = dist > 0
    if outside.any():
        values = after.data[rows[outside], cols[outside]]
        d = dist[outside]
        lines.append(
            f"new cost reaches {d.max():.2f} m beyond the marker edge; lethal (100) up to "
            f"{d[values == 100].max() if (values == 100).any() else 0:.2f} m, >= 99 up to "
            f"{d[values >= 99].max() if (values >= 99).any() else 0:.2f} m"
        )
        steps = []
        lower = 0.0
        for limit in (0.1, 0.2, 0.3, 0.5, 0.75, 1.0, 1.5, 2.0):
            ring = (d > lower) & (d <= limit)
            if ring.any():
                steps.append(f"{lower:.2f}-{limit:.2f} m: max {values[ring].max()}")
            lower = limit
        if steps:
            lines.append("cost by distance from the edge: " + "; ".join(steps))
    else:
        lines.append("cost only inside the marker (no inflation in this grid)")
    return lines


# ----------------------------------------------------------------------------------------------
# Robot state
# ----------------------------------------------------------------------------------------------


class Monitor:
    def __init__(self, node):
        self._lock = threading.Lock()
        self.slam: SlamStatus | None = None
        self.status: NavigationStatus | None = None
        self.lost: bool | None = None
        self._odom: tuple[float, Pose] | None = None
        self._localizer: tuple[float, Pose] | None = None
        self.wheel_odom: Pose | None = None
        node.create_subscription(SlamStatus, "/navis/slam_status", self._on_slam, 10)
        node.create_subscription(NavigationStatus, "/navis/run_management/global_status", self._on_status, 10)
        node.create_subscription(Bool, "/navis/localization_lost", self._on_lost, 10)
        node.create_subscription(Odometry, "/navis/odom", self._on_odom, 10)
        node.create_subscription(Odometry, "/navis/odom_raw", self._on_wheel_odom, 10)
        node.create_subscription(PoseStamped, "/navis/localizer_pose", self._on_localizer, 10)

    def _on_slam(self, m: SlamStatus) -> None:
        self.slam = m

    def _on_status(self, m: NavigationStatus) -> None:
        self.status = m

    def _on_lost(self, m: Bool) -> None:
        self.lost = m.data

    def _on_odom(self, m: Odometry) -> None:
        p = m.pose.pose
        with self._lock:
            self._odom = (time.monotonic(), Pose(p.position.x, p.position.y, yaw_of(p.orientation)))

    def _on_wheel_odom(self, m: Odometry) -> None:
        p = m.pose.pose
        self.wheel_odom = Pose(p.position.x, p.position.y, yaw_of(p.orientation))

    def _on_localizer(self, m: PoseStamped) -> None:
        p = m.pose
        with self._lock:
            self._localizer = (time.monotonic(), Pose(p.position.x, p.position.y, yaw_of(p.orientation)))

    def reset_pose(self) -> None:
        with self._lock:
            self._odom = self._localizer = None
        self.lost = None
        self.status = None

    def pose(self, max_age: float = 2.0) -> Pose | None:
        with self._lock:
            for sample in (self._odom, self._localizer):
                if sample is not None and time.monotonic() - sample[0] < max_age:
                    return sample[1]
        return None

    def navigating(self, map_name: str | None = None) -> bool:
        s = self.slam
        return s is not None and s.navigation.state and (map_name is None or s.navigation.name == map_name)


# ----------------------------------------------------------------------------------------------
# The check
# ----------------------------------------------------------------------------------------------


class MapEditCheck:
    def __init__(self, args):
        self.args = args
        self.map_name = args.map
        self.test_name = args.map + args.test_suffix
        self.out = LOG_DIR / time.strftime("map_edit_check_%Y%m%d_%H%M%S")
        (self.out / "grids").mkdir(parents=True, exist_ok=True)
        self.lines: list[str] = []
        self.grid_topics: dict[str, str] = {}  # topic -> Navis type
        self.rosapi = False
        self.base_pkg: MapPackage | None = None
        self.test_zip: bytes | None = None  # what we last uploaded as the test map
        self.test_map_exists = False
        self.original_nav: str = ""  # map navigation ran on when the reload stage started
        self.saved_pose: Pose | None = None

        params = ["--ros-args", "--params-file", str(CONFIG_DIR / "navis.yaml")]
        rclpy.init(args=params, signal_handler_options=SignalHandlerOptions.NO)
        self.http = NavisHTTPClient(
            parameter_overrides=[
                Parameter("base_url", value=f"http://{args.robot_ip}:{args.http_port}"),
                Parameter("download_timeout", value=TRANSFER_TIMEOUT),
            ]
        )
        self.ws = NavisWebsocketClient(
            parameter_overrides=[
                Parameter("ws_url", value=f"ws://{args.robot_ip}:{args.ws_port}"),
                Parameter("service_timeout", value=15.0),
            ]
        )
        # Catch raw messages of topics the bridge does not know (occupancy grids).
        self._raw_lock = threading.Lock()
        self._raw: dict[str, tuple[float, dict]] = {}
        self._raw_wanted: set[str] = set()
        bridge_publish = self.ws._handle_publish

        def handle_publish(data: dict) -> None:
            topic = data.get("topic")
            if topic in self._raw_wanted:
                with self._raw_lock:
                    self._raw[topic] = (time.monotonic(), data.get("msg") or {})
            else:
                bridge_publish(data)

        self.ws._handle_publish = handle_publish

        self.node = rclpy.create_node("navis_map_edit_check")
        self.monitor = Monitor(self.node)
        self.initialpose_pub = self.node.create_publisher(PoseWithCovarianceStamped, "/navis/initialpose", 10)
        self._clients = {}
        self.executor = MultiThreadedExecutor(num_threads=6)
        for node in (self.http, self.ws, self.node):
            self.executor.add_node(node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    # --- Report ---------------------------------------------------------------------------------

    def say(self, text: str = "") -> None:
        print(text)
        self.lines.append(text)

    def heading(self, title: str) -> None:
        self.say()
        self.say(f"## {title}")
        self.say()

    def note(self, text: str) -> None:
        self.say(f"- {text}")

    def warn(self, text: str) -> None:
        self.say(f"- **!** {text}")

    def block(self, text: str, lang: str = "") -> None:
        self.say(f"```{lang}")
        for line in text.rstrip("\n").splitlines():
            self.say(line)
        self.say("```")

    def write_report(self) -> Path:
        path = self.out / "report.md"
        header = [
            "# Navis map edit check",
            "",
            f"{time.strftime('%Y-%m-%d %H:%M:%S')}, robot {self.args.robot_ip}, map `{self.map_name}`, "
            f"test map `{self.test_name}`, stages {', '.join(self.args.stages)}",
        ]
        path.write_text("\n".join(header + self.lines) + "\n", encoding="utf-8")
        return path

    # --- Helpers --------------------------------------------------------------------------------

    @staticmethod
    def wait_for(condition, timeout: float, period: float = 0.1) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if condition():
                return True
            time.sleep(period)
        return bool(condition())

    def ask(self, question: str) -> bool:
        """y = go, s/n = skip, q = quit. With --yes every question is answered yes."""
        if self.args.yes:
            print(f"\n{question} yes (--yes)")
            return True
        while True:
            answer = input(f"\n{question} [y]es / [s]kip / [q]uit: ").strip().lstrip("﻿").lower()
            if answer in ("y", "yes"):
                return True
            if answer in ("s", "skip", "n", "no"):
                return False
            if answer in ("q", "quit"):
                raise Quit

    def ask_observation(self, question: str) -> None:
        if self.args.yes:  # nobody there to look
            self.note(f"{question} -> not checked (--yes)")
            return
        answer = input(f"\n{question}\n  (type what you see, Enter to skip): ").strip()
        if answer:
            self.note(f'{question} -> operator: "{answer}"')

    def call(self, srv_type, name: str, request=None, timeout: float = 20.0):
        key = (srv_type, name)
        if key not in self._clients:
            client = self.node.create_client(srv_type, name)
            if not client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError(f"service {name} not available")
            self._clients[key] = client
        future = self._clients[key].call_async(request if request is not None else srv_type.Request())
        if not self.wait_for(future.done, timeout, period=0.05):
            raise RuntimeError(f"{name} did not respond within {timeout:.0f} s")
        return future.result()

    def list_maps(self) -> dict:
        r = self.call(GetMapList, "/navis/get_map_list")
        if not r.success:
            raise RuntimeError(f"could not list maps: {r.message}")
        return {m.map_name: m for m in r.maps}

    @staticmethod
    def maps_diff(before: dict, after: dict) -> str:
        parts = []
        for name in sorted(set(after) - set(before)):
            parts.append(f"new `{name}` (id {after[name].id}, time {after[name].map_time})")
        for name in sorted(set(before) - set(after)):
            parts.append(f"gone `{name}`")
        for name in sorted(set(before) & set(after)):
            a, b = before[name], after[name]
            if (a.id, a.map_time, list(a.tasks)) != (b.id, b.map_time, list(b.tasks)):
                parts.append(
                    f"changed `{name}`: id {a.id} -> {b.id}, time {a.map_time} -> {b.map_time}, "
                    f"tasks {list(a.tasks)} -> {list(b.tasks)}"
                )
        return "; ".join(parts) or "no change in the map list"

    def export(self, name: str) -> bytes:
        path = self.out / f"export_{name}.zip"
        r = self.call(
            ExportMap,
            "/navis/export_map",
            ExportMap.Request(map_name=name, save_path=str(path)),
            timeout=TRANSFER_TIMEOUT + 10,
        )
        if not r.success:
            raise RuntimeError(f"export of {name!r} failed: {r.message}")
        return path.read_bytes()

    def upload(self, data: bytes, label: str) -> ImportMap.Response:
        # The file is called like the map: as upload_renamed.zip Navis 1.6.2 said success but added no map.
        path = self.out / label / f"{self.test_name}.zip"
        path.parent.mkdir(exist_ok=True)
        path.write_bytes(data)
        return self.call(
            ImportMap, "/navis/import_map", ImportMap.Request(file_path=str(path)), timeout=TRANSFER_TIMEOUT + 10
        )

    def nav_op(self, id_type: str, op_type: str, name: str, service: str = "/navis/nav_input") -> NavInput.Response:
        request = NavInput.Request(file_name=name, op_type=op_type, id_type=id_type)
        return self.call(NavInput, service, request, timeout=90.0)

    def stop_navigation(self) -> float | None:
        name = self.monitor.slam.navigation.name if self.monitor.slam else ""
        t0 = time.monotonic()
        r = self.nav_op(NavInput.Request.ID_NAVIGATION, NavInput.Request.OP_STOP, name)
        if not self.wait_for(lambda: not self.monitor.navigating(), NAVIGATION_STOP_TIMEOUT, period=0.2):
            self.warn(f"navigation did not stop within {NAVIGATION_STOP_TIMEOUT:.0f} s (response: {r.message!r})")
            return None
        return time.monotonic() - t0

    def start_navigation(self, name: str) -> float | None:
        self.monitor.reset_pose()
        t0 = time.monotonic()
        r = self.nav_op(NavInput.Request.ID_NAVIGATION, NavInput.Request.OP_START, name, service="/navis/slam_operate")
        if not self.wait_for(lambda: self.monitor.navigating(name), NAVIGATION_START_TIMEOUT, period=0.2):
            self.warn(f"navigation on `{name}` did not start within {NAVIGATION_START_TIMEOUT:.0f} s ({r.message!r})")
            return None
        return time.monotonic() - t0

    def wait_localized(self, timeout: float = LOCALIZATION_TIMEOUT) -> tuple[float | None, Pose | None]:
        t0 = time.monotonic()

        def localized() -> bool:
            st = self.monitor.status
            return (
                self.monitor.pose(max_age=1.0) is not None
                and self.monitor.lost is not True
                and (st is None or st.status != NavigationStatus.LOCALIZATION_LOST)
            )

        ok = self.wait_for(localized, timeout, period=0.2)
        return (time.monotonic() - t0 if ok else None), self.monitor.pose(max_age=5.0)

    def localization_line(self, label: str, seconds: float | None, pose: Pose | None) -> None:
        st = self.monitor.status
        status = f"global_status {st.status} {st.text!r}" if st else "no global_status"
        lost = {True: "localization_lost=true", False: "localization_lost=false", None: "no localization_lost"}[
            self.monitor.lost
        ]
        if seconds is None:
            self.warn(f"{label}: not localized within {LOCALIZATION_TIMEOUT:.0f} s ({lost}, {status}, pose {pose})")
            return
        error = f", {self.saved_pose.error_to(pose)} from the saved pose" if self.saved_pose and pose else ""
        self.note(f"{label}: localized after {seconds:.1f} s at {pose}{error} ({lost}, {status})")

    def seed_pose(self, pose: Pose) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x = pose.x
        msg.pose.pose.position.y = pose.y
        msg.pose.pose.orientation.z = math.sin(pose.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(pose.yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25  # as RViz sends it
        msg.pose.covariance[35] = 0.068
        self.monitor.reset_pose()
        self.initialpose_pub.publish(msg)
        time.sleep(3.0)
        seconds, after = self.wait_localized()
        self.localization_line(f"after seeding {pose}", seconds, after)

    # --- Navis topics (raw) ---------------------------------------------------------------------

    def rosapi_call(self, service: str, srv_type: str, args: dict | None = None) -> dict | None:
        try:
            data = self.ws._call_service(service, srv_type, args or {})
        except NavisError as e:
            self.note(f"`{service}`: {e}")
            return None
        if not data.get("result", False):
            self.note(f"`{service}` failed: {str(data.get('values'))[:200]}")
            return None
        values = data.get("values")
        return values if isinstance(values, dict) else {}

    def find_grid_topics(self) -> None:
        """Add the occupancy grids Navis has now: the costmaps only exist while navigation runs."""
        topics = self.rosapi_call("/rosapi/topics", "rosapi/Topics") or {}
        for n, t in zip(topics.get("topics") or [], topics.get("types") or []):
            if t.replace("/msg/", "/") == GRID_TYPE and n not in self.grid_topics:
                self.grid_topics[n] = GRID_TYPE
                self.note(f"occupancy grid topic: `{n}`")

    def capture_grid(self, topic: str, navis_type: str, timeout: float | None = None) -> Grid | None:
        timeout = timeout or self.args.grid_timeout
        t0 = time.monotonic()
        with self._raw_lock:
            self._raw.pop(topic, None)
        self._raw_wanted.add(topic)
        try:
            self.ws._send({"op": "subscribe", "topic": topic, "type": navis_type})
            ok = self.wait_for(lambda: topic in self._raw and self._raw[topic][0] >= t0, timeout)
        except NavisError as e:
            self.note(f"subscribe to `{topic}` failed: {e}")
            return None
        finally:
            try:
                self.ws._send({"op": "unsubscribe", "topic": topic})
            except NavisError:
                pass
            self._raw_wanted.discard(topic)
        if not ok:
            return None
        try:
            return Grid.from_msg(topic, self._raw[topic][1])
        except (ValueError, TypeError, KeyError) as e:
            self.warn(f"could not read `{topic}`: {e}")
            return None

    def capture_grids(self, label: str) -> dict[str, Grid]:
        grids = {}
        for topic, navis_type in self.grid_topics.items():
            grid = self.capture_grid(topic, navis_type)
            if grid is None:
                self.note(f"{label}: nothing on `{topic}` within {self.args.grid_timeout:.0f} s")
                continue
            safe = topic.strip("/").replace("/", "_")
            grid.save_png(self.out / "grids" / f"{label}_{safe}.png")
            np.save(self.out / "grids" / f"{label}_{safe}.npy", grid.data)
            grids[topic] = grid
        return grids

    # --- Stage 1: inspect -----------------------------------------------------------------------

    def connect(self) -> None:
        print(f"Connecting to Navis at {self.args.robot_ip} ...")
        if not self.wait_for(lambda: self.ws._ws is not None, 10.0):
            raise RuntimeError("no websocket connection to Navis")
        if not self.wait_for(lambda: self.monitor.slam is not None, 5.0):
            raise RuntimeError("no /slam_status from Navis")
        maps = self.list_maps()
        if self.map_name not in maps:
            raise RuntimeError(f"map {self.map_name!r} not found (maps: {', '.join(maps)})")
        self.test_map_exists = self.test_name in maps

    def stage_inspect(self) -> None:
        self.heading("1. Robot")
        for label, service in (("software", "/navis/get_software_versions"), ("devices", "/navis/get_device_versions")):
            r = self.call(GetVersions, service)
            if r.success:
                items = [f"{v.id} {v.version or v.software_version}".strip() for v in r.versions]
                self.note(f"{label}: {', '.join(items)}")
            else:
                self.note(f"{label}: {r.message}")
        s = self.monitor.slam
        for label, m in (
            ("navigation", s.navigation),
            ("3D mapping", s.mapping_3d),
            ("2D mapping", s.mapping_2d),
            ("recording", s.record),
        ):
            self.note(f"{label}: {'running' if m.state else 'off'} {m.name!r} {m.task!r}".rstrip())
        maps = self.list_maps()
        self.note(
            "maps: " + "; ".join(f"`{n}` (id {m.id}, {m.map_time}, tasks {list(m.tasks)})" for n, m in maps.items())
        )
        info = self.call(GetMapInfo, "/navis/get_map_info", GetMapInfo.Request(map_name=self.map_name))
        if info.success:
            i = info.info
            self.note(
                f"map_info `{self.map_name}`: {i.width} x {i.height} px at {i.resolution} m, origin "
                f"({i.origin.position.x}, {i.origin.position.y}), tasks {list(info.tasks)}"
            )
        else:
            self.warn(f"map_info `{self.map_name}`: {info.message}")

        self.heading("1. Navis topics and services (rosapi)")
        topics = self.rosapi_call("/rosapi/topics", "rosapi/Topics")
        if topics is not None:
            self.rosapi = True
            names, types = topics.get("topics") or [], topics.get("types") or []
            types = types if len(types) == len(names) else [""] * len(names)
            (self.out / "topics.txt").write_text("\n".join(f"{n} {t}" for n, t in zip(names, types)) + "\n")
            self.note(f"{len(names)} topics (all in topics.txt); the ones that look map-related:")
            for n, t in zip(names, types):
                if INTERESTING.search(n) or INTERESTING.search(t):
                    self.say(f"  - `{n}` {t}")
                if t.replace("/msg/", "/") == GRID_TYPE:
                    self.grid_topics[n] = GRID_TYPE
        services = self.rosapi_call("/rosapi/services", "rosapi/Services")
        if services is not None:
            names = services.get("services") or []
            (self.out / "services.txt").write_text("\n".join(names) + "\n")
            self.note(f"{len(names)} services (all in services.txt); the ones that look map-related:")
            for n in names:
                if INTERESTING.search(n):
                    t = self.rosapi_call("/rosapi/service_type", "rosapi/ServiceType", {"service": n})
                    self.say(f"  - `{n}` {(t or {}).get('type', '')}")
        for topic in self.args.grid_topic:
            self.grid_topics.setdefault(topic, GRID_TYPE)
        if not self.grid_topics:
            self.note("no occupancy grid topic found; trying `/map`")
            self.grid_topics["/map"] = GRID_TYPE

        self.heading("1. Occupancy grids")
        if not self.monitor.navigating():
            self.note("navigation is not running; the costmaps (and maybe /map) are only published while it runs")
        grids = self.capture_grids("inspect")
        for g in grids.values():
            self.note(g.describe())
        for topic in set(self.grid_topics) - set(grids):
            if topic == "/map" and not self.rosapi:
                del self.grid_topics[topic]  # guessed and absent: do not wait for it again

    # --- Stage 2: export ------------------------------------------------------------------------

    def describe_package(self, data: bytes, name: str, label: str) -> MapPackage:
        pkg = read_package(data)
        z = zipfile.ZipFile(io.BytesIO(data))
        pattern = name_pattern(name)
        self.note(f"{label}: {len(data)} bytes, {len(pkg.entries)} entries:")
        for entry, size in pkg.entries:
            content = z.read(entry)
            hits = len(pattern.findall(content.decode("utf-8"))) if is_text(content) else content.count(name.encode())
            where = " (name in path)" if pattern.search(entry) else ""
            kind = "text" if is_text(content) else "binary"
            self.say(f"  - `{entry}` {size} bytes, {kind}, map name {hits}x inside{where}")
        return pkg

    def show_text_entries(self, data: bytes) -> None:
        z = zipfile.ZipFile(io.BytesIO(data))
        for info in z.infolist():
            content = z.read(info)
            if info.is_dir() or not is_text(content):
                continue
            text = content.decode("utf-8")
            if len(text) > 4000:
                text = text[:4000] + f"\n... ({len(content)} bytes in total)"
            self.say(f"`{info.filename}`:")
            self.block(text)

    def stage_export(self) -> None:
        self.heading(f"2. Exported package of `{self.map_name}`")
        data = self.export(self.map_name)
        pkg = self.describe_package(data, self.map_name, "ZIP")
        self.base_pkg = pkg
        self.show_text_entries(data)
        if not pkg.meta:
            self.warn("no map .yaml (with image and resolution) found in the ZIP")
        else:
            self.note(f"map yaml `{pkg.yaml_entry}`: {pkg.meta}")
            origin = pkg.meta.get("origin") or [0, 0, 0]
            if len(origin) > 2 and abs(float(origin[2])) > 1e-6:
                self.warn(f"origin yaw is {origin[2]} rad: the editor has to rotate footprints into the image")
        if not pkg.png:
            self.warn("no map PNG found in the ZIP")
            return
        self.note(f"map PNG `{pkg.png_entry}`")

        self.heading("2. Map PNG")
        img = Image.open(io.BytesIO(pkg.png))
        img.load()
        self.note(
            f"mode {img.mode}, {img.width} x {img.height} px, info {dict((k, str(v)[:60]) for k, v in img.info.items())}"
        )
        if img.mode == "P":
            self.note(f"palette entries used: {sorted(set(np.asarray(img).ravel().tolist()))[:20]}")
        grey = np.asarray(img.convert("L"))
        classify, rule = occupancy_classes(pkg.meta)
        values, counts = np.unique(grey, return_counts=True)
        self.note(f"grey values (as map_server reads them with {rule}):")
        for v, c in sorted(zip(values, counts), key=lambda vc: -vc[1])[:15]:
            self.say(f"  - {v}: {c} px ({100 * c / grey.size:.2f} %) -> {classify(int(v))}")
        if len(values) > 15:
            self.say(f"  - ... {len(values)} distinct values in total")
        masks = class_masks(grey, classify)
        self.note(", ".join(f"{k} {v.sum()} px" for k, v in masks.items()))
        info = self.call(GetMapInfo, "/navis/get_map_info", GetMapInfo.Request(map_name=self.map_name))
        if info.success and (info.info.width, info.info.height) != (img.width, img.height):
            self.warn(f"PNG size differs from map_info ({info.info.width} x {info.info.height})")
        # Does a decode / encode round trip keep the file? (the editor rewrites the PNG)
        again = Image.open(io.BytesIO(render_png(img)))
        same = again.mode == img.mode and np.array_equal(np.asarray(again), np.asarray(img))
        self.note(f"Pillow round trip keeps mode and pixels: {same}")
        (self.out / "base_map.png").write_bytes(pkg.png)

        r = self.call(
            GetMapImage, "/navis/get_map_image", GetMapImage.Request(map_name=self.map_name), timeout=TRANSFER_TIMEOUT
        )
        if r.success:
            shown = bytes(r.image.data)
            if shown == pkg.png:
                self.note("`/downloadpng` returns the same file as the PNG in the ZIP")
            else:
                other = Image.open(io.BytesIO(shown))
                same_pixels = other.size == img.size and np.array_equal(np.asarray(other.convert("L")), grey)
                self.note(
                    f"`/downloadpng` returns a different file: mode {other.mode}, {other.size}, same grey pixels: {same_pixels}"
                )
                (self.out / "downloadpng.png").write_bytes(shown)
        else:
            self.note(f"`/downloadpng`: {r.message}")

        self.heading("2. Pixel <-> map conversion")
        res = float(pkg.meta.get("resolution", 0) or 0)
        ox, oy = (float(v) for v in (pkg.meta.get("origin") or [0, 0])[:2])
        h = img.height
        for px, py in ((0, 0), (100, 200), (img.width // 2, h // 2)):
            r = self.call(
                PixelToMap,
                "/navis/pixel_to_map",
                PixelToMap.Request(map_name=self.map_name, png_x=float(px), png_y=float(py)),
            )
            ex, ey = ox + px * res, oy + (h - py) * res
            got = f"({r.position.x:.3f}, {r.position.y:.3f})" if r.success else r.message
            self.note(f"pixel ({px}, {py}) -> Navis {got}, yaml formula ({ex:.3f}, {ey:.3f})")
        for x, y in ((ox + 1.0, oy + 2.0), (0.0, 0.0)):
            r = self.call(
                MapToPixel, "/navis/map_to_pixel", MapToPixel.Request(map_name=self.map_name, position=_point(x, y))
            )
            ex, ey = (x - ox) / res if res else 0, h - (y - oy) / res if res else 0
            got = f"({r.png_x:.2f}, {r.png_y:.2f})" if r.success else r.message
            self.note(f"map ({x:.3f}, {y:.3f}) -> Navis pixel {got}, yaml formula ({ex:.2f}, {ey:.2f})")

    # --- Stage 3: import ------------------------------------------------------------------------

    def stage_import(self) -> None:
        self.heading(f"3. Importing a renamed copy as `{self.test_name}`")
        if self.base_pkg is None:
            raise RuntimeError("the import stage needs the export stage")
        base_zip = (self.out / f"export_{self.map_name}.zip").read_bytes()
        maps = self.list_maps()
        if self.test_name in maps:
            if not self.ask(
                f"Test map {self.test_name!r} already exists (from an earlier run?). Delete it and start over?"
            ):
                self.note(f"kept the existing `{self.test_name}`; import stage skipped")
                return
            r = self.call(DeleteMap, "/navis/delete_map", DeleteMap.Request(map_name=self.test_name))
            self.note(f"deleted the old test map: {r.success} {r.message!r}")
            maps = self.list_maps()
        if not self.ask(
            f"Upload a copy of {self.map_name!r} renamed to {self.test_name!r}? ({self.map_name!r} is not touched)"
        ):
            self.note("skipped")
            return
        renamed, changes = rename_zip(base_zip, self.map_name, self.test_name)
        self.note("renamed: " + ("; ".join(changes) if changes else "the map name appears nowhere, ZIP unchanged"))
        r = self.upload(renamed, "upload_renamed")
        after = self.list_maps()
        self.note(f"import: success {r.success}, {r.message!r}; {self.maps_diff(maps, after)}")
        self.test_map_exists = self.test_name in after
        if not self.test_map_exists:
            self.warn(f"`{self.test_name}` is not in the map list after the import")
            return
        self.test_zip = renamed

        back = self.export(self.test_name)
        self.describe_package(back, self.test_name, f"re-export of `{self.test_name}`")
        self.compare_packages(renamed, back)

        if self.ask(f"Import the same ZIP again (over the existing {self.test_name!r})?"):
            before = self.list_maps()
            r = self.upload(renamed, "upload_renamed_again")
            self.note(
                f"second import of the same name: success {r.success}, {r.message!r}; "
                f"{self.maps_diff(before, self.list_maps())}"
            )

        if self.ask(f"Rename {self.test_name!r} and back, to see if Navis renames the files inside?"):
            other = self.test_name + "_r"
            r = self.call(
                RenameMap, "/navis/rename_map", RenameMap.Request(map_name=self.test_name, new_map_name=other)
            )
            self.note(f"rename to `{other}`: {r.success} {r.message!r}")
            if r.success:
                self.describe_package(self.export(other), other, f"export after rename to `{other}`")
                r = self.call(
                    RenameMap, "/navis/rename_map", RenameMap.Request(map_name=other, new_map_name=self.test_name)
                )
                self.note(f"rename back: {r.success} {r.message!r}")
                if not r.success:
                    self.warn(f"the test map is now called `{other}`")

    def compare_packages(self, sent: bytes, back: bytes) -> None:
        a, b = zipfile.ZipFile(io.BytesIO(sent)), zipfile.ZipFile(io.BytesIO(back))
        names_a, names_b = set(a.namelist()), set(b.namelist())
        if names_a != names_b:
            self.note(
                f"entries differ: only uploaded {sorted(names_a - names_b)}, only exported {sorted(names_b - names_a)}"
            )
        for n in sorted(names_a & names_b):
            if a.read(n) != b.read(n):
                self.note(f"`{n}` differs between upload and re-export")
        if names_a == names_b and all(a.read(n) == b.read(n) for n in names_a):
            self.note("re-export is identical to the upload")

    # --- Stage 4: areas -------------------------------------------------------------------------

    def set_areas(self, areas: list[dict]) -> bool:
        """Replace all areas of the test map (Navis 1.6.2 ignores `action` and always replaces the list)."""
        r = self.rosapi_call(
            "/map_layer/set_areas", "tools_msgs/setAreas", {"action": 0, "map_name": self.test_name, "areas": areas}
        )
        return bool(r and r.get("success"))

    def make_plan(self, start: Pose, goal: Pose, frame: str = "map_2d") -> list[tuple[float, float]] | None:
        """Path from Navis's global planner, [] if it finds none. Plans only, nothing is executed."""

        def stamped(p: Pose) -> dict:
            q = {"x": 0.0, "y": 0.0, "z": math.sin(p.yaw / 2), "w": math.cos(p.yaw / 2)}
            return {
                "header": {"frame_id": frame},
                "pose": {"position": {"x": p.x, "y": p.y, "z": 0.0}, "orientation": q},
            }

        args = {"start": stamped(start), "goal": stamped(goal), "tolerance": 0.0}
        values = self.rosapi_call("/move_base/make_plan", "nav_msgs/GetPlan", args)
        if values is None:
            return None
        poses = [p["pose"]["position"] for p in (values.get("plan") or {}).get("poses") or []]
        return [(p["x"], p["y"]) for p in poses]

    @staticmethod
    def describe_plan(path: list[tuple[float, float]] | None, box: Box) -> str:
        if path is None:
            return "make_plan failed"
        if not path:
            return "no path"
        length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        gap = min(math.hypot(max(box.x0 - x, 0, x - box.x1), max(box.y0 - y, 0, y - box.y1)) for x, y in path)
        return f"{length:.2f} m long, passes {gap:.2f} m from the square"

    def wait_area(self, box: Box, present: bool, timeout: float = 15.0) -> float | None:
        """Seconds until the square is (or is no longer) blocked in the global costmap, or None."""
        topic = "/move_base/global_costmap/costmap"
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            grid = self.capture_grid(topic, GRID_TYPE)
            if grid is not None:
                r0, r1, c0, c1 = grid.cell_range(box)
                if bool((grid.data[r0:r1, c0:c1] >= 99).mean() > 0.5) == present:
                    return time.monotonic() - t0
            time.sleep(0.2)
        return None

    def stage_areas(self) -> None:
        self.heading("4. Keep-out areas")
        s = self.monitor.slam
        if any(m.state for m in (s.mapping_3d, s.mapping_2d, s.record)):
            raise RuntimeError("mapping or recording is running; stop it first")
        if not self.test_map_exists:
            raise RuntimeError(f"test map {self.test_name!r} does not exist; run the import stage first")
        if self.monitor.status is not None and self.monitor.status.status in (
            NavigationStatus.TASK_IN_PROGRESS,
            NavigationStatus.TASK_PAUSED,
            NavigationStatus.TASK_ABNORMALLY_PAUSED,
        ):
            raise RuntimeError("a task is running or paused; cancel it first")
        self.original_nav = s.navigation.name if s.navigation.state else ""
        if not self.ask(f"Restart navigation on {self.test_name!r} and set test areas on it (no motion)?"):
            self.note("skipped")
            return
        self.wait_for(lambda: self.monitor.wheel_odom is not None, 5.0)
        wheels = self.monitor.wheel_odom
        try:
            self._area_steps()
        finally:
            now = self.monitor.wheel_odom
            if wheels and now:
                self.note(f"wheel odometry moved {wheels.error_to(now)} during this stage")
            self.set_areas([])
            self.restore()

    def _area_steps(self) -> None:
        if self.monitor.navigating() and self.stop_navigation() is None:
            return
        self.set_areas([])
        if self.start_navigation(self.test_name) is None:
            return
        self.localization_line("start", *self.wait_localized())
        time.sleep(5.0)  # the first pose may still be corrected
        pose = self.monitor.pose()
        if pose is None:
            self.warn("no pose, cannot place the test square")
            return
        self.find_grid_topics()
        baseline = self.capture_grids("areas_baseline")
        grid = baseline.get("/move_base/global_costmap/costmap")
        if grid is None:
            self.warn("no global costmap")
            return
        # A free 0.5 m square about 2 m away (inside the 6 x 6 m local costmap), and a goal behind it.
        res = grid.resolution
        size = max(2, round(self.args.marker_size / res))
        robot = ((pose.y - grid.oy) / res, (pose.x - grid.ox) / res)
        free = (grid.data >= 0) & (grid.data < 99)
        spot = pick_marker(free, size, round(0.3 / res), robot, res, near=2.0)
        if spot is None:
            self.warn("no free spot 2-8 m from the robot for the test square")
            return
        x0, y0 = grid.ox + spot[1] * res, grid.oy + spot[0] * res
        box = Box(x0, y0, x0 + size * res, y0 + size * res)
        cx, cy = (box.x0 + box.x1) / 2, (box.y0 + box.y1) / 2
        heading = math.atan2(cy - pose.y, cx - pose.x)
        goal, before = None, None
        for extra in (1.2, 1.5, 1.0, 2.0):
            d = math.hypot(cx - pose.x, cy - pose.y) + extra
            goal = Pose(pose.x + d * math.cos(heading), pose.y + d * math.sin(heading), heading)
            before = self.make_plan(pose, goal)
            if before:
                break
        self.note(f"test square {box}; plan to {goal} without it: {self.describe_plan(before, box)}")
        corners = ((box.x0, box.y0), (box.x1, box.y0), (box.x1, box.y1), (box.x0, box.y1))
        area = {
            "id": "editcheck",
            "type": 0,
            "data": 0.0,
            "title": "editcheck",
            "isBlock": True,
            "enable": True,
            "points": [{"x": x, "y": y, "z": 0.0} for x, y in corners],
        }
        self.note(f"set_areas: success {self.set_areas([area])}")
        seconds = self.wait_area(box, present=True)
        self.note(f"blocked in the global costmap after {seconds:.1f} s" if seconds else "never in the global costmap")
        self.check_marker("area set", baseline, box)
        self.note(f"plan with the area: {self.describe_plan(self.make_plan(pose, goal), box)}")
        self.note(f"plan into the area: {self.describe_plan(self.make_plan(pose, Pose(cx, cy, heading)), box)}")

        if self.stop_navigation() is None or self.start_navigation(self.test_name) is None:
            return
        self.localization_line("after a navigation restart", *self.wait_localized())
        self.note(f"area still blocked after the restart: {self.wait_area(box, present=True) is not None}")

        self.note(f"set_areas with an empty list: success {self.set_areas([])}")
        seconds = self.wait_area(box, present=False)
        self.note(f"gone from the costmap after {seconds:.1f} s" if seconds else "**still in the costmap**")
        self.note(f"plan without the area: {self.describe_plan(self.make_plan(pose, goal), box)}")

    # --- Stage 5: reload ------------------------------------------------------------------------

    def marker_png(self, pkg: MapPackage) -> tuple[bytes, Box] | None:
        img = Image.open(io.BytesIO(pkg.png))
        img.load()
        grey = np.asarray(img.convert("L"))
        classify, _ = occupancy_classes(pkg.meta)
        masks = class_masks(grey, classify)
        res = float(pkg.meta["resolution"])
        ox, oy = (float(v) for v in pkg.meta["origin"][:2])
        h = img.height
        size = max(2, round(self.args.marker_size / res))
        if self.args.marker:
            x, y = self.args.marker
            col, row = round((x - ox) / res - size / 2), round(h - (y - oy) / res - size / 2)
        else:
            pose = self.saved_pose
            robot = (h - (pose.y - oy) / res, (pose.x - ox) / res) if pose else None
            spot = pick_marker(masks["free"], size, round(1.5 / res), robot, res)
            if spot is None:
                self.warn("no free spot 2-8 m from the robot for the marker; give one with --marker X Y")
                return None
            row, col = spot
        box = Box(ox + col * res, oy + (h - row - size) * res, ox + (col + size) * res, oy + (h - row) * res)
        fill = occupied_fill(img, grey, masks["occupied"], bool(int(pkg.meta.get("negate", 0) or 0)))
        edited = img.copy()
        ImageDraw.Draw(edited).rectangle([col, row, col + size - 1, row + size - 1], fill=fill)
        png = render_png(edited)
        (self.out / "marker_map.png").write_bytes(png)
        self.note(f"marker: {size} x {size} px at pixel (col {col}, row {row}) = {box}, fill value {fill}")
        return png, box

    def check_marker(self, label: str, baseline: dict[str, Grid], box: Box) -> bool:
        grids = self.capture_grids(label)
        seen = False
        for topic, grid in grids.items():
            lines = marker_report(baseline.get(topic), grid, box)
            self.note(f"{label}, `{topic}`: " + lines[0])
            for line in lines[1:]:
                self.say(f"  - {line}")
            r0, r1, c0, c1 = grid.cell_range(box)
            if r0 < r1 and c0 < c1 and (grid.data[r0:r1, c0:c1] >= 99).mean() > 0.5:
                seen = True
        if not grids:
            self.note(f"{label}: no occupancy grid received, cannot tell whether the marker is loaded")
        return seen

    def stage_reload(self) -> None:
        self.heading("5. Reloading an edited map")
        s = self.monitor.slam
        busy = [
            n
            for n, m in (("3D mapping", s.mapping_3d), ("2D mapping", s.mapping_2d), ("recording", s.record))
            if m.state
        ]
        if busy:
            raise RuntimeError(f"{', '.join(busy)} is running; stop it first")
        if not self.test_map_exists:
            raise RuntimeError(f"test map {self.test_name!r} does not exist; run the import stage first")
        st = self.monitor.status
        if (
            self.monitor.navigating()
            and st is not None
            and st.status
            in (
                NavigationStatus.TASK_IN_PROGRESS,
                NavigationStatus.TASK_PAUSED,
                NavigationStatus.TASK_ABNORMALLY_PAUSED,
            )
        ):
            raise RuntimeError("a task is running or paused; cancel it first")
        self.original_nav = s.navigation.name if s.navigation.state else ""
        if self.original_nav:
            self.wait_for(lambda: self.monitor.pose() is not None, 5.0)
            self.saved_pose = self.monitor.pose()
            self.note(f"navigation was running on `{self.original_nav}`; saved pose {self.saved_pose}")
        else:
            self.note("navigation was not running; no pose to save")
        if not self.ask(
            f"Restart navigation on the test map {self.test_name!r} several times (the base does not move; "
            f"navigation on {self.original_nav or 'nothing'!r} is offered back at the end)?"
        ):
            self.note("skipped")
            return
        try:
            self._reload_steps()
        finally:
            self.restore()

    def _reload_steps(self) -> None:
        test = self.test_name
        if self.monitor.navigating():
            t = self.stop_navigation()
            self.note(f"stopped navigation on `{self.original_nav}` in {t:.1f} s" if t is not None else "stop failed")
            if t is None:
                return
        t = self.start_navigation(test)
        if t is None:
            return
        self.note(f"started navigation on `{test}` in {t:.1f} s")
        seconds, pose = self.wait_localized()
        self.localization_line("automatic relocalization on start", seconds, pose)
        if self.saved_pose is None and pose is not None:
            self.saved_pose = pose  # reference for the later restarts
        if self.saved_pose is not None:
            self.seed_pose(self.saved_pose)
        self.find_grid_topics()
        baseline = self.capture_grids("baseline")
        for g in baseline.values():
            self.note(g.describe())

        zip_data = self.test_zip or self.export(test)
        pkg = read_package(zip_data)
        if not pkg.png or not pkg.meta:
            raise RuntimeError("the test map package has no map PNG or .yaml")
        marked = self.marker_png(pkg)
        if marked is None:
            return
        png, box = marked
        edited = replace_entry(zip_data, pkg.png_entry, png)

        self.heading("5. Upload while navigating")
        before = self.list_maps()
        r = self.upload(edited, "upload_marker")
        self.note(
            f"import over `{test}` while navigation runs on it: success {r.success}, {r.message!r}; "
            f"{self.maps_diff(before, self.list_maps())}"
        )
        if not r.success and self.ask(f"Import refused. Delete {test!r} while navigating on it, then import?"):
            d = self.call(DeleteMap, "/navis/delete_map", DeleteMap.Request(map_name=test))
            self.note(f"delete while navigating: {d.success} {d.message!r}")
            r = self.upload(edited, "upload_marker_after_delete")
            self.note(f"import after delete: success {r.success}, {r.message!r}")
            self.test_map_exists = test in self.list_maps()
        if not r.success:
            self.warn("could not upload the edited map while navigating; trying with navigation stopped")
            if self.stop_navigation() is None:
                return
            r = self.upload(edited, "upload_marker_stopped")
            self.note(f"import with navigation stopped: success {r.success}, {r.message!r}")
            if not r.success or self.start_navigation(test) is None:
                return
            self.localization_line("relocalization", *self.wait_localized())
        else:
            self.test_zip = edited
            self.note("navigation still running: " + str(self.monitor.navigating(test)))
            if self.check_marker("after upload only", baseline, box):
                self.note("**the marker is live right after the upload, without any reload**")
                return

            for id_type in (NavInput.Request.ID_SET_MAP, NavInput.Request.ID_CHANGE_MAP):
                self.heading(f"5. Hot swap with `{id_type}`")
                if not self.ask(f"Call nav_input {id_type} start {test!r} while navigating (no motion)?"):
                    self.note("skipped")
                    continue
                self.monitor.reset_pose()
                t0 = time.monotonic()
                try:
                    res = self.nav_op(id_type, NavInput.Request.OP_START, test)
                    self.note(
                        f"{id_type}: result {res.result}, success {res.success}, {res.message!r} "
                        f"after {time.monotonic() - t0:.1f} s"
                    )
                except RuntimeError as e:
                    self.note(f"{id_type}: {e}")
                    continue
                time.sleep(HOT_SWAP_SETTLE)
                self.note(f"navigation running on `{test}`: {self.monitor.navigating(test)}")
                self.localization_line(f"after {id_type}", *self.wait_localized())
                if self.check_marker(f"after {id_type}", baseline, box):
                    self.note(f"**`{id_type}` loads the edited PNG without restarting navigation**")
                    self.ask_observation(f"Does the Navis web UI show the marker square ({box})?")
                    return

        self.heading("5. Full navigation restart")
        if not self.ask(f"Stop and start navigation on {test!r} (no motion)?"):
            self.note("skipped")
            return
        t_stop = self.stop_navigation()
        if t_stop is None:
            return
        t_start = self.start_navigation(test)
        if t_start is None:
            return
        self.note(f"stop {t_stop:.1f} s, start {t_start:.1f} s")
        self.localization_line("automatic relocalization after restart", *self.wait_localized())
        if self.saved_pose is not None:
            self.seed_pose(self.saved_pose)
        if self.check_marker("after restart", baseline, box):
            self.note("**a navigation restart loads the edited PNG**")
        self.ask_observation(f"Does the Navis web UI show the marker square ({box})?")

    def restore(self) -> None:
        self.heading("Restore")
        try:
            target = self.original_nav
            if self.monitor.navigating(self.test_name):
                question = (
                    f"Stop navigation on {self.test_name!r} and start it on {target!r} again?"
                    if target
                    else f"Stop navigation on {self.test_name!r}?"
                )
                if self.ask(question):
                    self.stop_navigation()
                    if target and self.start_navigation(target) is not None:
                        self.localization_line(f"back on `{target}`", *self.wait_localized())
                        if self.saved_pose is not None:
                            self.seed_pose(self.saved_pose)
            nav = self.monitor.slam.navigation
            self.note(f"navigation now: {'running on `' + nav.name + '`' if nav.state else 'off'}")
        except Quit:
            pass
        except Exception as e:  # noqa: BLE001
            self.warn(f"restore failed: {e}; check navigation in the web UI")

    def offer_delete_test_map(self) -> None:
        if not self.test_map_exists or self.monitor.navigating(self.test_name):
            return
        try:
            if self.ask(f"Delete the test map {self.test_name!r}?"):
                r = self.call(DeleteMap, "/navis/delete_map", DeleteMap.Request(map_name=self.test_name))
                self.note(f"deleted `{self.test_name}`: {r.success} {r.message!r}")
                self.test_map_exists = not r.success
        except (Quit, RuntimeError):
            pass

    # --- Run ------------------------------------------------------------------------------------

    def run(self) -> int:
        code = 0
        try:
            self.connect()
            for stage in STAGES:
                if stage in self.args.stages:
                    getattr(self, f"stage_{stage}")()
            self.offer_delete_test_map()
            print("\nDone.")
        except Quit:
            print("\nQuit.")
            code = 1
        except KeyboardInterrupt:
            self.warn("interrupted")
            code = 130
        except Exception as e:  # noqa: BLE001
            self.warn(f"error: {e}")
            code = 1
        finally:
            if self.test_map_exists:
                self.note(f"the test map `{self.test_name}` is still on the robot")
            path = self.write_report()
            print(f"\nReport: {path}\nAll files: {self.out}")
            self.executor.shutdown()
            for node in (self.node, self.ws, self.http):
                node.destroy_node()
            rclpy.try_shutdown()
        return code


def _point(x: float, y: float):
    from geometry_msgs.msg import Point

    return Point(x=float(x), y=float(y), z=0.0)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robot-ip", default="192.168.6.102")
    parser.add_argument("--http-port", type=int, default=8880)
    parser.add_argument("--ws-port", type=int, default=9090)
    parser.add_argument("--map", required=True, help="the base map; it is exported, never changed")
    parser.add_argument("--test-suffix", default="_editcheck", help="test map name = MAP + this (default _editcheck)")
    parser.add_argument("--stages", nargs="+", choices=STAGES, default=list(STAGES), help="stages to run (default all)")
    parser.add_argument(
        "--marker",
        type=float,
        nargs=2,
        metavar=("X", "Y"),
        help="centre of the marker square in the map (default: a free spot 2-8 m from the robot)",
    )
    parser.add_argument("--marker-size", type=float, default=0.5, help="marker square side in m (default 0.5)")
    parser.add_argument(
        "--grid-topic",
        action="append",
        default=[],
        metavar="TOPIC",
        help="also watch this nav_msgs/OccupancyGrid topic (repeatable)",
    )
    parser.add_argument(
        "--yes", action="store_true", help="answer yes to every question (someone still has to be at the robot)"
    )
    parser.add_argument("--grid-timeout", type=float, default=10.0, help="wait this long for each grid (s)")
    args = parser.parse_args()
    if "reload" in args.stages and "export" not in args.stages:
        parser.error("the reload stage needs the export stage")
    if "import" in args.stages and "export" not in args.stages:
        parser.error("the import stage needs the export stage")
    return MapEditCheck(args).run()


if __name__ == "__main__":
    sys.exit(main())
