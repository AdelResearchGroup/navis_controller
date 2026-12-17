"""A small stand-in for the Navis HTTP and websocket APIs, for testing without a robot.

It answers with the example data from the Navis user manual and records everything it receives,
so tests can check what the bridge nodes sent. Navigation starts and stops instantly
(``/slam_status`` follows slam_operate and /input/op).

It also simulates a very simple base: velocity commands on ``motion_topic`` move it, and while
navigation is running a real-time task (/realtime_task) or a stored task (/run_list_task) drives it
to each task point in turn (turn towards the point, drive, turn to the heading) and reports progress
on /run_management/global_status and /run_management/task_status. /odom (map pose) and /odom_raw
(pose since startup) follow the simulated base; /initialpose re-localizes it, and
/run_management/navi_task/cancel cancels the task. Map areas are stored, and blocked ones show up in
the global costmap and stop make_plan (which plans a straight line) while navigating on their map. Obstacles, speed ramps and loops are not
simulated.

Use from tests:

    fake = FakeNavis()          # port 0 = pick free ports
    fake.start()
    ... fake.http_port, fake.ws_port, fake.http_requests, fake.ws_received ...
    fake.stop()

Or run standalone and point the launch file at it:

    python3 test/fake_navis_server.py --http-port 8880 --ws-port 9090 -v
    ros2 launch navis_controller navis.launch.py robot_ip:=127.0.0.1
"""

import argparse
import asyncio
import json
import math
import threading
import time
from collections.abc import Callable
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional
from urllib.parse import parse_qs, urlparse

import websockets

USERNAME = "agilex"
PASSWORD = "NTdhMTE5NGNiMDczY2U4YjNiYjM2NWU0YjgwNWE5YWU="
FAKE_PNG = b"\x89PNG\r\n\x1a\n" + b"fake map image"

MAP_INFO = {"gridHeight": 1000, "gridWidth": 1200, "originX": -10.0, "originY": -20.0, "resolution": 0.05}

# Task "p1" on map "office", from the manual's set_list_task example (theta in degrees,
# index sent as "point-1", speed as an int).
TASK_P1 = {
    "taskName": "p1",
    "gridItemIdx": 0,
    "mode": "point",
    "speed": 1,
    "evadible": 1,
    "mapName": "office",
    "editedName": "p1",
    "remark": "",
    "personName": "",
    "points": [
        {
            "isNew": True,
            "index": "point-1",
            "pointType": "navigation",
            "pointName": "",
            "actions": [{"actionContent": "5", "actionType": "stop", "actionOrder": 0, "actionName": "wait"}],
            "position": {"x": -3.35, "y": 37.48, "theta": 78.24},
            "cpx": 0,
            "cpy": 0,
        },
        {
            "isNew": True,
            "index": "point-2",
            "pointType": "navigation",
            "pointName": "",
            "actions": [],
            "position": {"x": -2.45, "y": 34.53, "theta": 169.32},
            "cpx": 0,
            "cpy": 0,
        },
    ],
}

# Messages streamed to subscribers, in the ROS 1 JSON form Navis uses.
TOPIC_MESSAGES = {
    "/slam_status": {
        "nav": {"state": True, "name": "office", "task": "p1"},
        "mapping_3d": {"state": False, "name": ""},
        "mapping_2d": {"state": False, "name": ""},
        "record": {"state": False, "name": ""},
    },
    "/interface_management/BMS_status": {
        "batteryCurrent": -1.5,
        "SOH": 98,
        "SOC": 76,
        "batteryTemperature": 25.0,
        "batteryVoltage": 26.4,
    },
    "/run_management/global_status": {"map_name": "office", "status": 0, "text": ""},
}

# Simulated base and navigation
START_POSE = (1.5, -2.0, 0.0)  # map pose (x, y, yaw) at startup
NAV_LINEAR = 0.5  # m/s, speed of a real-time task (stored tasks use their own speed)
NAV_ANGULAR = 1.0  # rad/s
NAV_XY_TOLERANCE = 0.03  # m
NAV_YAW_TOLERANCE = math.radians(1.0)
NAV_PERIOD = 0.02  # s, control period of the simulated navigation

# global_status codes (navis_msgs/NavigationStatus)
WAITING_FOR_TASK, TASK_IN_PROGRESS, TASK_CANCELLED, TASK_COMPLETED = 0, 1, 2, 3


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _stamp() -> dict:
    now = time.time()
    return {"secs": int(now), "nsecs": int((now % 1) * 1e9)}


def _odometry(frame_id: str, x: float, y: float, yaw: float, v: float, w: float) -> dict:
    return {
        "header": {"stamp": _stamp(), "frame_id": frame_id, "seq": 0},
        "child_frame_id": "base_link",
        "pose": {
            "pose": {
                "position": {"x": x, "y": y, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)},
            },
            "covariance": [0.0] * 36,
        },
        "twist": {
            "twist": {"linear": {"x": v, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": w}},
            "covariance": [0.0] * 36,
        },
    }


def _standard(data="", ok=True, msg=None) -> dict:
    return {"success": ok, "code": 0 if ok else -1, "msg": msg or ("success" if ok else "failure"), "data": data}


class FakeNavis:
    def __init__(self, http_port: int = 0, ws_port: int = 0, publish_period: float = 0.1, verbose: bool = False):
        self._http_port_req = http_port
        self._ws_port_req = ws_port
        self.publish_period = publish_period
        self.verbose = verbose

        # What the fake received (inspect these in tests)
        self.http_requests: list[tuple[str, str, dict, object]] = []  # (method, path, query, json body)
        self.ws_received: list[dict] = []
        self.logins = 0
        self.pings = 0
        self.connections = 0  # total websocket connections accepted so far

        # Knobs for tests
        self.echo_ids = True  # echo the call_service "id" in service_response
        self.auth_error_as_http_401 = False  # reject bad tokens with HTTP 401 instead of code 1012
        self.motion_topic = "/cmd_vel"  # velocity commands on this topic move the simulated base
        self.task_theta_in_degrees = True  # units of task point "theta" (the manual's examples use degrees)
        self.service_delay: Callable[[str, dict], float] = lambda service, args: 0.0

        self.costmap_delay = 0.0  # s until changed areas show up in the global costmap

        self.valid_tokens: set[str] = set()
        self.tasks = {("office", "p1"): json.loads(json.dumps(TASK_P1))}
        self.topic_messages = json.loads(json.dumps(TOPIC_MESSAGES))  # deep copy: navigation state changes

        self.areas: dict[str, list[dict]] = {}  # map name -> areas, as in /map_layer/set_areas
        self._areas_before: tuple[float, list[dict]] = (0.0, [])  # when they last changed, and from what

        self._conns: list[dict] = []
        self._motion_lock = threading.Lock()
        self._motion = {"x": 0.0, "y": 0.0, "yaw": 0.0, "v": 0.0, "w": 0.0, "t": time.monotonic()}
        self._map_offset = START_POSE  # map pose of the odom_raw origin (changed by /initialpose)
        self._nav: Optional[dict] = None  # the running task: name, points [(x, y, yaw)], index, speed
        self._http: Optional[ThreadingHTTPServer] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._ws_server = None
        self._ws_thread: Optional[threading.Thread] = None

    # ------------------------------------------------------------------ lifecycle

    def start(self) -> None:
        self._http = ThreadingHTTPServer(("127.0.0.1", self._http_port_req), _make_http_handler(self))
        threading.Thread(target=self._http.serve_forever, daemon=True).start()

        self._loop = asyncio.new_event_loop()
        ready = threading.Event()
        startup_error: list[BaseException] = []

        async def serve():
            # websockets >= 14 needs a running loop when serve() is constructed
            server = await websockets.serve(self._ws_handler, "127.0.0.1", self._ws_port_req, max_size=None)
            self._navigator_task = asyncio.ensure_future(self._navigator())
            return server

        def run():
            asyncio.set_event_loop(self._loop)
            try:
                self._ws_server = self._loop.run_until_complete(serve())
            except BaseException as exc:  # noqa: BLE001
                startup_error.append(exc)
                ready.set()
                return
            ready.set()
            self._loop.run_forever()

        self._ws_thread = threading.Thread(target=run, daemon=True)
        self._ws_thread.start()
        if not ready.wait(5.0):
            raise RuntimeError("fake websocket server did not start")
        if startup_error:
            raise RuntimeError("fake websocket server did not start") from startup_error[0]

    def stop(self) -> None:
        if self._http is not None:
            self._http.shutdown()
            self._http.server_close()
        if self._loop is not None and self._ws_server is not None:

            async def shutdown():
                self._navigator_task.cancel()
                self._ws_server.close()
                await self._ws_server.wait_closed()

            try:
                asyncio.run_coroutine_threadsafe(shutdown(), self._loop).result(timeout=5.0)
            except Exception:  # noqa: BLE001
                pass
            self._loop.call_soon_threadsafe(self._loop.stop)
            self._ws_thread.join(timeout=5.0)

    @property
    def http_port(self) -> int:
        return self._http.server_address[1]

    @property
    def ws_port(self) -> int:
        return self._ws_server.sockets[0].getsockname()[1]

    # ------------------------------------------------------------------ test helpers

    @property
    def subscriptions(self) -> set:
        """Topics subscribed on any open connection."""
        subs = set()
        for conn in list(self._conns):
            subs |= conn["subs"]
        return subs

    def expire_tokens(self) -> None:
        """Make every issued token invalid, as if it had expired."""
        self.valid_tokens.clear()

    def drop_connections(self) -> None:
        """Close every websocket connection from the server side."""
        for conn in list(self._conns):
            asyncio.run_coroutine_threadsafe(conn["ws"].close(), self._loop)

    def published(self, topic: str) -> list[dict]:
        """Messages the client published to a Navis topic."""
        return [m.get("msg") for m in list(self.ws_received) if m.get("op") == "publish" and m.get("topic") == topic]

    def service_calls(self, service: str) -> list[dict]:
        return [m for m in list(self.ws_received) if m.get("op") == "call_service" and m.get("service") == service]

    def http_bodies(self, method: str, path: str) -> list:
        return [body for (m, p, _, body) in list(self.http_requests) if m == method and p == path]

    def _log(self, text: str) -> None:
        if self.verbose:
            print(text, flush=True)

    # ------------------------------------------------------------------ HTTP routes

    def handle_http(self, method: str, path: str, query: dict, body, headers) -> tuple[int, str, bytes]:
        if path.startswith("/apiUrl"):
            path = path[len("/apiUrl") :]
        self.http_requests.append((method, path, query, body))
        self._log(f"HTTP {method} {path} {query or ''} {json.dumps(body) if body is not None else ''}")

        if (method, path) == ("POST", "/user/passport/login"):
            body = body or {}
            if body.get("username") != USERNAME or body.get("password") != PASSWORD:
                return self._json(_standard(ok=False, msg="wrong username or password"))
            self.logins += 1
            token = f"token-{self.logins}"
            self.valid_tokens.add(token)
            return self._json(_standard(token))

        if headers.get("Authorization") not in self.valid_tokens:
            # What the real Navis does: HTTP 200 with code 1012 (not HTTP 401)
            if self.auth_error_as_http_401:
                return self._json(_standard(ok=False, msg="unauthorized"), status=401)
            body = _standard(ok=False, msg="The authorization value in the request header parameter is incorrect")
            body["code"] = 1012
            return self._json(body)

        route = {
            ("POST", "/slam_operate"): self._slam_operate,
            ("GET", "/map_list"): self._map_list,
            ("GET", "/map_info"): self._map_info,
            ("GET", "/downloadpng"): self._download_png,
            ("GET", "/download_map_zip"): self._download_map_zip,
            ("POST", "/download_map_list"): self._download_zip,
            ("GET", "/get_map/positon"): self._pixel_to_map,
            ("GET", "/get_world/positon"): self._map_to_pixel,
            ("GET", "/get_tasks"): self._get_task,
            ("POST", "/set_task"): self._set_task,
            ("DELETE", "/delete_task"): self._delete_task,
            ("POST", "/realtime_task"): self._realtime_task,
            ("POST", "/run_list_task"): self._run_list_task,
            ("GET", "/version_info"): lambda q, b: self._json(
                _standard(
                    [
                        {"id": "Navis Board", "version": "0.8.1.20230201_beta1"},
                        {"id": "Navis Brain", "version": "0.0.16.0109_beta"},
                        {"id": "Navis Bridge", "version": "0.0.2.0201_beta"},
                    ]
                )
            ),
            ("GET", "/dev_version"): lambda q, b: self._json(
                _standard(
                    [
                        {"id": "computer", "type": "X-7010", "s_version": "---", "h_version": "---"},
                    ]
                )
            ),
            ("GET", "/get_camera_list"): lambda q, b: self._json(
                _standard(
                    {
                        "total": 1,
                        "streams": [
                            {
                                "cameraId": "cam1",
                                "cameraName": "front",
                                "onDemand": False,
                                "disableAudio": True,
                                "rtspUrl": "rtsp://127.0.0.1/front",
                            },
                        ],
                    }
                )
            ),
        }.get((method, path))
        if route is not None:
            try:
                return route(query, body)
            except ValueError as e:  # like Navis (tornado): HTTP 500 with a Python traceback
                text = f'Traceback (most recent call last):\n  File "libs/maplist.py"\nValueError: {e}'
                return 500, "text/plain", text.encode()
        if path in {
            "/rename_map",
            "/delete_map",
            "/upload_map_zip",
            "/add_camera",
            "/set_camera",
            "/delete_camera",
        }:
            return self._json(_standard())
        return self._json(_standard(ok=False, msg=f"unknown endpoint {method} {path}"), status=404)

    @staticmethod
    def _json(obj, status: int = 200) -> tuple[int, str, bytes]:
        return status, "application/json;charset=UTF-8", json.dumps(obj).encode("utf-8")

    def set_navigation(self, running: bool, map_name: str = "office") -> None:
        """Set the navigation state reported on /slam_status."""
        nav = {"state": running, "name": map_name if running else "", "task": ""}
        status = dict(self.topic_messages["/slam_status"], nav=nav)
        self.topic_messages["/slam_status"] = status
        if not running and self._nav is not None:
            self._nav = None
            self._set_velocity(0.0, 0.0)
        self._set_global_status(WAITING_FOR_TASK)

    def _operate(self, op_type, id_type, map_name) -> None:
        if id_type == "navigation" and op_type in ("start", "stop"):
            self.set_navigation(op_type == "start", map_name or "")

    def _slam_operate(self, query, body):
        body = body or {}
        self._operate(body.get("opType"), body.get("idType"), body.get("fileName"))
        return self._json(_standard(f"{body.get('opType')} {body.get('idType')} success."))

    def _map_list(self, query, body):
        maps = [{"mapTime": "2022-12-15 15:00:53", "tasks": ["p1"], "mapName": "office", "id": 1671087653}]
        return self._json(_standard({"total": len(maps), "mapList": maps}))

    def _map_info(self, query, body):
        if query.get("mapName") != "office":
            return self._json(_standard(ok=False, msg="map not found"))
        return self._json(_standard({"mapInfo": MAP_INFO, "tasks": ["p1"]}))

    def _download_png(self, query, body):
        if query.get("mapName") != "office":
            return self._json(_standard(ok=False, msg="map not found"))
        return 200, "image/png", FAKE_PNG

    def _download_map_zip(self, query, body):
        # The real Navis answered "defeat" when given the map name; assume it wants the numeric map id.
        if query.get("id") != "1671087653":
            return self._json({"success": False, "code": -1, "msg": "defeat", "data": ""})
        return self._download_zip(query, body)

    def _download_zip(self, query, body):
        return 200, "application/octet-stream", b"PK\x03\x04fake zip"

    def _pixel_to_map(self, query, body):
        png_x, png_y = int(query["pngX"]), int(query["pngY"])  # like Navis: "300.0" is an error
        x = png_x * MAP_INFO["resolution"] + MAP_INFO["originX"]
        y = (MAP_INFO["gridHeight"] - png_y) * MAP_INFO["resolution"] + MAP_INFO["originY"]
        return self._json(_standard({"map_pose_x": x, "map_pose_y": y}))

    def _map_to_pixel(self, query, body):
        x, y = float(query["poseX"]), float(query["poseY"])
        png_x = (x - MAP_INFO["originX"]) / MAP_INFO["resolution"]
        png_y = MAP_INFO["gridHeight"] - (y - MAP_INFO["originY"]) / MAP_INFO["resolution"]
        return self._json(_standard({"png_pose_x": png_x, "png_pose_y": png_y}))

    def _get_task(self, query, body):
        task = self.tasks.get((query.get("mapName"), query.get("taskName")))
        if task is None:
            return self._json(_standard(ok=False, msg="task not found"))
        return self._json(_standard(task))

    def _set_task(self, query, body):
        body = body or {}
        self.tasks[(body.get("mapName"), body.get("editedName") or body.get("taskName"))] = body
        return self._json(_standard())

    def _delete_task(self, query, body):
        self.tasks.pop((query.get("mapName"), query.get("taskName")), None)
        return self._json(_standard())

    def _realtime_task(self, query, body):
        body = body or {}
        return self._start_task("realtime", body.get("points") or [], NAV_LINEAR)

    def _run_list_task(self, query, body):
        body = body or {}
        map_name = body.get("mapName")
        task = self.tasks.get((map_name, body.get("taskName")))
        if task is None:
            return self._json(_standard(ok=False, msg="task not found"))
        if map_name != self.topic_messages["/slam_status"]["nav"]["name"]:
            return self._json(_standard(ok=False, msg=f"navigation is not running on map {map_name}"))
        speed = float(task.get("speed") or NAV_LINEAR)
        return self._start_task(task.get("taskName"), task.get("points") or [], speed)

    # ------------------------------------------------------------------ websocket

    async def _ws_handler(self, ws, path=None):  # path: websockets < 10.1 passes it
        self.connections += 1
        conn = {"ws": ws, "subs": set()}
        self._conns.append(conn)
        self._log(f"WS connection #{self.connections}")
        publisher = asyncio.ensure_future(self._publisher(conn))
        try:
            async for raw in ws:
                msg = json.loads(raw if isinstance(raw, str) else raw.decode("utf-8"))
                self.ws_received.append(msg)
                op = msg.get("op")
                if op != "ping":
                    self._log(f"WS <- {json.dumps(msg)[:300]}")
                if op == "ping":
                    self.pings += 1
                    await ws.send(
                        json.dumps(
                            {"op": "pong", "timeStamp": msg.get("timeStamp"), "serverTime": int(time.time() * 1000)}
                        )
                    )
                elif op == "subscribe":
                    conn["subs"].add(msg.get("topic"))
                elif op == "unsubscribe":
                    conn["subs"].discard(msg.get("topic"))
                elif op == "publish" and msg.get("topic") == self.motion_topic:
                    self._command(msg.get("msg") or {})
                elif op == "publish" and msg.get("topic") == "/initialpose":
                    self._relocalize(msg.get("msg") or {})
                elif op == "publish" and msg.get("topic") == "/run_management/navi_task/cancel":
                    self.cancel_task()
                elif op == "call_service":
                    asyncio.ensure_future(self._answer(ws, msg))
        except websockets.ConnectionClosed:
            pass
        finally:
            publisher.cancel()
            self._conns.remove(conn)
            self._log("WS connection closed")

    async def _publisher(self, conn: dict) -> None:
        while True:
            for topic in list(conn["subs"]):
                msg = self._dynamic_message(topic) or self.topic_messages.get(topic)
                if msg is not None:
                    try:
                        await conn["ws"].send(json.dumps({"op": "publish", "topic": topic, "msg": msg}))
                    except Exception:  # noqa: BLE001
                        return
            await asyncio.sleep(self.publish_period)

    # ------------------------------------------------------------------ simulated base

    def _integrate(self) -> dict:
        """Advance the simulated base to now. It keeps the last velocity until told otherwise
        (no timeout of its own: the worst case for the bridge)."""
        with self._motion_lock:
            m = self._motion
            now = time.monotonic()
            dt, m["t"] = now - m["t"], now
            m["yaw"] += m["w"] * dt
            m["x"] += m["v"] * math.cos(m["yaw"]) * dt
            m["y"] += m["v"] * math.sin(m["yaw"]) * dt
            return dict(m)

    def _set_velocity(self, v: float, w: float) -> None:
        self._integrate()
        with self._motion_lock:
            self._motion["v"], self._motion["w"] = v, w

    def _command(self, msg: dict) -> None:
        v = float((msg.get("linear") or {}).get("x") or 0.0)
        w = float((msg.get("angular") or {}).get("z") or 0.0)
        self._set_velocity(v, w)

    def map_pose(self) -> tuple[float, float, float, float, float]:
        """The simulated base in the map: x, y, yaw, v, w."""
        m = self._integrate()
        ox, oy, oyaw = self._map_offset
        x = ox + math.cos(oyaw) * m["x"] - math.sin(oyaw) * m["y"]
        y = oy + math.sin(oyaw) * m["x"] + math.cos(oyaw) * m["y"]
        return x, y, _wrap(oyaw + m["yaw"]), m["v"], m["w"]

    def _relocalize(self, msg: dict) -> None:
        """/initialpose: move the map offset so that the base is at the given map pose."""
        pose = (msg.get("pose") or {}).get("pose") or {}
        p, q = pose.get("position") or {}, pose.get("orientation") or {}
        qx, qy, qz, qw = (float(q.get(k) or 0.0) for k in ("x", "y", "z", "w"))
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        m = self._integrate()
        oyaw = yaw - m["yaw"]
        ox = float(p.get("x") or 0.0) - (math.cos(oyaw) * m["x"] - math.sin(oyaw) * m["y"])
        oy = float(p.get("y") or 0.0) - (math.sin(oyaw) * m["x"] + math.cos(oyaw) * m["y"])
        self._map_offset = (ox, oy, oyaw)

    # ------------------------------------------------------------------ simulated navigation

    def _set_global_status(self, status: int, text: str = "") -> None:
        map_name = self.topic_messages["/slam_status"]["nav"]["name"]
        self.topic_messages["/run_management/global_status"] = {"map_name": map_name, "status": status, "text": text}

    def _set_task_status(self, reached: bool) -> None:
        nav = self._nav
        self.topic_messages["/run_management/task_status"] = {
            "task_name": nav["name"],
            "task_type": "MUTIPOINT",
            "total_looptimes": 1,
            "loop_index": 1,
            "task_index": nav["index"],
            "total_tasks": len(nav["points"]),
            "countdown": 0,
            "isGoalReach": reached,
        }

    @property
    def navigation_status(self) -> int:
        return self.topic_messages["/run_management/global_status"]["status"]

    def _start_task(self, name: str, points: list, speed: float):
        if not self.topic_messages["/slam_status"]["nav"]["state"]:
            return self._json(_standard(ok=False, msg="navigation is not running"))
        if not points:
            return self._json(_standard(ok=False, msg="no task points"))
        goals = []
        for p in points:
            pos = p.get("position") or {}
            theta = float(pos.get("theta") or 0.0)
            goals.append(
                (
                    float(pos.get("x") or 0.0),
                    float(pos.get("y") or 0.0),
                    _wrap(math.radians(theta) if self.task_theta_in_degrees else theta),
                )
            )
        self._nav = {"name": name, "points": goals, "index": 0, "speed": max(0.1, min(1.5, speed))}
        self._set_task_status(False)
        self._set_global_status(TASK_IN_PROGRESS)
        return self._json(_standard())

    def cancel_task(self) -> None:
        if self._nav is not None:
            self._nav = None
            self._set_velocity(0.0, 0.0)
            self._set_global_status(TASK_CANCELLED, "task cancelled")

    async def _navigator(self) -> None:
        while True:
            await asyncio.sleep(NAV_PERIOD)
            try:
                self._navigate_step()
            except Exception as e:  # noqa: BLE001
                self._log(f"navigation step failed: {e}")

    def _navigate_step(self) -> None:
        """One control step: turn towards the point, drive to it, then turn to its heading."""
        nav = self._nav
        if nav is None:
            return
        x, y, yaw, _, _ = self.map_pose()
        gx, gy, gyaw = nav["points"][nav["index"]]
        dist = math.hypot(gx - x, gy - y)

        def turn(error: float) -> float:
            w = max(-NAV_ANGULAR, min(NAV_ANGULAR, 3.0 * error))
            return math.copysign(max(abs(w), 0.05), error)

        if dist > NAV_XY_TOLERANCE:
            bearing_error = _wrap(math.atan2(gy - y, gx - x) - yaw)
            if abs(bearing_error) > math.radians(20.0):
                self._set_velocity(0.0, turn(bearing_error))
            else:
                v = min(nav["speed"], max(0.05, dist))
                self._set_velocity(v, max(-NAV_ANGULAR, min(NAV_ANGULAR, 2.0 * bearing_error)))
            return
        heading_error = _wrap(gyaw - yaw)
        if abs(heading_error) > NAV_YAW_TOLERANCE:
            self._set_velocity(0.0, turn(heading_error))
            return
        self._set_velocity(0.0, 0.0)  # point reached
        self._set_task_status(True)
        if nav["index"] + 1 < len(nav["points"]):
            nav["index"] += 1
            self._set_task_status(False)
        else:
            self._nav = None
            self._set_global_status(TASK_COMPLETED, "task completed")

    def _blocked(self, x: float, y: float) -> bool:
        """Is the point within 0.45 m (the footprint's half width) of a blocked area of the navigated map?
        Areas count as their bounding boxes."""
        nav = self.topic_messages["/slam_status"]["nav"]
        changed, before = self._areas_before
        live = time.monotonic() - changed >= self.costmap_delay
        for area in self.areas.get(nav["name"], []) if live else before:
            if area["isBlock"] and area["enable"]:
                xs, ys = [p["x"] for p in area["points"]], [p["y"] for p in area["points"]]
                if math.hypot(max(min(xs) - x, 0, x - max(xs)), max(min(ys) - y, 0, y - max(ys))) < 0.45:
                    return True
        return False

    def _costmap(self) -> Optional[dict]:
        if not self.topic_messages["/slam_status"]["nav"]["state"]:
            return None
        n, res, origin = 100, 0.1, -5.0
        cells = [origin + (i + 0.5) * res for i in range(n)]
        return {
            "header": {"stamp": _stamp(), "frame_id": "map_2d", "seq": 0},
            "info": {
                "map_load_time": {"secs": 0, "nsecs": 0},
                "resolution": res,
                "width": n,
                "height": n,
                "origin": {
                    "position": {"x": origin, "y": origin, "z": 0.0},
                    "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                },
            },
            "data": [99 if self._blocked(x, y) else 0 for y in cells for x in cells],
        }

    def _make_plan(self, args: dict) -> dict:
        a, b = (args[k]["pose"]["position"] for k in ("start", "goal"))
        n = 20
        line = [(a["x"] + (b["x"] - a["x"]) * i / n, a["y"] + (b["y"] - a["y"]) * i / n) for i in range(n + 1)]
        header = {"stamp": _stamp(), "frame_id": "map_2d", "seq": 0}
        poses = [
            {
                "header": header,
                "pose": {"position": {"x": x, "y": y, "z": 0.0}, "orientation": args["goal"]["pose"]["orientation"]},
            }
            for x, y in line
        ]
        blocked = any(self._blocked(x, y) for x, y in line)
        return {"plan": {"header": header, "poses": [] if blocked else poses}}

    def _dynamic_message(self, topic: str):
        if topic == "/move_base/global_costmap/costmap":
            return self._costmap()
        if topic == "/odom_raw":
            m = self._integrate()
            return _odometry("odom", m["x"], m["y"], m["yaw"], m["v"], m["w"])
        if topic == "/odom":  # map pose (Navis sends the ROS 1 "/map")
            return _odometry("/map", *self.map_pose())
        if topic == "/imu/data":
            m = self._integrate()
            now = time.time()
            return {
                "header": {"stamp": {"secs": int(now), "nsecs": int((now % 1) * 1e9)}, "frame_id": "imu", "seq": 0},
                "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(m["yaw"] / 2), "w": math.cos(m["yaw"] / 2)},
                "orientation_covariance": [0.0] * 9,
                "angular_velocity": {"x": 0.0, "y": 0.0, "z": m["w"]},
                "angular_velocity_covariance": [0.0] * 9,
                "linear_acceleration": {"x": 0.0, "y": 0.0, "z": 9.81},
                "linear_acceleration_covariance": [0.0] * 9,
            }
        if topic == "/interface_management/robot_status":
            m = self._integrate()
            return {
                "linear_velocity": m["v"],
                "angular_velocity": m["w"],
                "fault_code": 0,
                "base_state": 0,
                "control_mode": 1,
            }
        return None

    async def _answer(self, ws, msg: dict) -> None:
        service, args = msg.get("service"), msg.get("args") or {}
        await asyncio.sleep(self.service_delay(service, args))
        result, values = True, {}
        if service == "/input/op":
            self._operate(args.get("op_type"), args.get("id_type"), args.get("file_name"))
            values = {"success": True, "message": f"{args.get('op_type')} {args.get('id_type')} success."}
        elif service == "/run_management/pause":
            values = {"success": True, "message": f"pause={args.get('pause')}"}
        elif service in (
            "/run_management/next_goal",
            "/run_management/switch_obstacle_avoid_model",
            "/find_charger/set_charge",
        ):
            values = {"success": True, "message": f"data={args.get('data')}"}
        elif service == "/find_charger/set_charge_point":
            values = {}
        elif service == "/find_charger/get_charge_point":
            values = {
                "get_charge_point": True,
                "charge_point": {"x": -6.903390407562256, "y": 1.3843873739242554, "theta": 1.7618789011855123},
            }
        elif service == "/find_charger/set_charge_level":
            values = {
                "message": "success.",
                "min_charge_level": args.get("min_charge_level"),
                "max_charge_level": args.get("max_charge_level"),
                "success": True,
            }
        elif service == "/map_layer/get_areas":
            values = {"success": True, "message": "", "areas": self.areas.get(args.get("map_name"), [])}
        elif service == "/map_layer/set_areas":
            self._areas_before = (time.monotonic(), self.areas.get(args["map_name"], []))
            self.areas[args["map_name"]] = args["areas"]
            values = {"success": True, "message": ""}
        elif service == "/move_base/make_plan" and self.topic_messages["/slam_status"]["nav"]["state"]:
            values = self._make_plan(args)
        else:
            result, values = False, f"unknown service {service}"
        response = {"op": "service_response", "service": service, "result": result, "values": values}
        if self.echo_ids and "id" in msg:
            response["id"] = msg["id"]
        try:
            await ws.send(json.dumps(response))
        except Exception:  # noqa: BLE001
            pass


def _make_http_handler(fake: FakeNavis):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):  # silence default stderr logging
            pass

        def _handle(self, method: str) -> None:
            url = urlparse(self.path)
            query = {k: v[0] for k, v in parse_qs(url.query, keep_blank_values=True).items()}
            length = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(length) if length else b""
            body = None
            if raw and "json" in (self.headers.get("Content-Type") or ""):
                body = json.loads(raw)
            status, content_type, data = fake.handle_http(method, url.path, query, body, self.headers)
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            self._handle("GET")

        def do_POST(self):
            self._handle("POST")

        def do_DELETE(self):
            self._handle("DELETE")

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description="Fake Navis HTTP + websocket server")
    parser.add_argument("--http-port", type=int, default=8880)
    parser.add_argument("--ws-port", type=int, default=9090)
    parser.add_argument("-v", "--verbose", action="store_true", help="print every request")
    parser.add_argument("--navigation-off", action="store_true", help="start with navigation stopped")
    parser.add_argument("--motion-topic", default="/cmd_vel", help="topic that moves the simulated base")
    parser.add_argument(
        "--theta-radians", action="store_true", help="read task point theta as radians (default: degrees)"
    )
    args = parser.parse_args()

    fake = FakeNavis(args.http_port, args.ws_port, verbose=args.verbose)
    if args.navigation_off:
        fake.set_navigation(False)
    fake.motion_topic = args.motion_topic
    fake.task_theta_in_degrees = not args.theta_radians
    fake.start()
    print(f"Fake Navis: http://127.0.0.1:{fake.http_port}  ws://127.0.0.1:{fake.ws_port}  (Ctrl-C to stop)")
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        fake.stop()


if __name__ == "__main__":
    main()
