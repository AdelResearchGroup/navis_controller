"""Start or stop planning on a copy of a map, for simulations that plan with the real Navis.

A planning_only bridge (see the README) only writes areas to maps named <map>_sim. This makes that copy and starts
navigation on it, so Navis plans on it; stop ends navigation and deletes the copy. The base does not move, but
navigation runs: nobody should send the robot tasks meanwhile. Stops if navigation already runs on another map.

    python3 tools/planning_map.py start --map office
    python3 tools/planning_map.py stop --map office

It runs its own bridge nodes: use a ROS_DOMAIN_ID without another bridge.
"""

import argparse
import sys
from types import SimpleNamespace

import rclpy
from map_edit_check import MapEditCheck, rename_zip
from navis_msgs.srv import DeleteMap

SUFFIX = "_sim"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", choices=("start", "stop"))
    parser.add_argument("--map", required=True, help="the map to copy; it is exported, never changed")
    parser.add_argument("--robot-ip", default="192.168.6.102")
    parser.add_argument("--http-port", type=int, default=8880)
    parser.add_argument("--ws-port", type=int, default=9090)
    args = parser.parse_args()
    if args.map.endswith(SUFFIX):
        parser.error(f"--map is the original map, without {SUFFIX}")

    # MapEditCheck has the map transfers and navigation start / stop; its stages are not run
    navis = MapEditCheck(
        SimpleNamespace(**vars(args), test_suffix=SUFFIX, stages=["planning_map"], grid_timeout=10.0, yes=True)
    )
    name = args.map + SUFFIX
    try:
        navis.connect()
        running = navis.monitor.slam.navigation
        if running.state and running.name != name:
            raise RuntimeError(f"navigation runs on {running.name!r}: stop it first")
        if args.action == "start":
            if name not in navis.list_maps():
                data, _ = rename_zip(navis.export(args.map), args.map, name)
                navis.upload(data, "upload_sim")
                if name not in navis.list_maps():
                    raise RuntimeError(f"Navis did not add {name!r}")
                print(f"Copied {args.map} to {name}")
            if not running.state and navis.start_navigation(name) is None:
                raise RuntimeError("navigation did not start")
            seconds, pose = navis.wait_localized()
            print(f"Navigation runs on {name}; the robot is at {pose}" + ("" if seconds else " (NOT localized)"))
        else:
            if running.state and navis.stop_navigation() is None:
                raise RuntimeError("navigation did not stop")
            if name in navis.list_maps():
                r = navis.call(DeleteMap, "/navis/delete_map", DeleteMap.Request(map_name=name))
                if not r.success:
                    raise RuntimeError(f"could not delete {name!r}: {r.message}")
            print(f"Navigation is off and {name} is deleted")
        return 0
    except RuntimeError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1
    finally:
        navis.executor.shutdown()
        for node in (navis.node, navis.ws, navis.http):
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
