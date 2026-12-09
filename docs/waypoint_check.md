# Waypoint check: navigate the robot to a pose

`tools/waypoint_check.py` sends the robot to a position and heading on a Navis map, then measures how
close it gets. Use it to check that navigation through the bridge works, and to find out whether Navis
reads task headings in degrees or radians.

**This script moves the robot.** It is not part of the automated test suite, and `pixi run test`
never runs it. Run it yourself, standing next to the robot.

## Before you start

**Workspace**

- Build the workspace once with `pixi run build`. The script imports the bridge nodes and `navis_msgs`
  from the build.
- Your computer must reach the robot's HTTP port (default 8880) and websocket port (default 9090).

**Robot**

- The map you want to use already exists on the robot. Check in the Navis web UI or with
  `ros2 service call /navis/get_map_list ...`.
- No mapping or recording is running. Stop them in the web UI first.
- No other task is running. The script refuses to start if one is in progress or paused.
- The robot is localized on the map, or you know its pose well enough to pass `--initial-pose`.
- The RC transmitter is not in control (control mode 3). While it is, Navis probably cannot drive the
  base. The script warns about this.

**Safety**

- The e-stop and the RC transmitter are within reach.
- The path between the robot and the goal is clear, with room for the robot to turn in place.
- The first goal is short. See [First run on a new robot](#first-run-on-a-new-robot).

## Configuration

The script starts its own `navis_http` and `navis_websocket` nodes with
[`config/navis.yaml`](../config/navis.yaml). The robot address comes from the command line, so you
don't need to edit the config to run it. One setting matters for this test:

| Parameter (`navis_http`) | Default | Meaning |
|---|---|---|
| `task_theta_in_degrees` | `true` | the unit the bridge uses for the task point heading (`theta`) it sends to Navis |

If the check finds that Navis reads headings in the other unit, change this in `config/navis.yaml`
(see [Heading units](#heading-units)). To try radians for a single run, add `--theta-radians` instead
of editing the file.

Velocity forwarding (`cmd_vel_enabled`) stays off. Navis drives the base itself; the script never
publishes velocity commands.

## Running it

Give the goal either as a pose on the map or relative to where the robot is now:

```bash
# Map pose: x, y in metres, heading in degrees (0 = map +x axis, counter-clockwise positive)
pixi run waypoint-check --robot-ip 192.168.6.102 --map office --goal 2.0 1.5 90

# Relative: 1 m forward, 0 m left, then turn 90° left
pixi run waypoint-check --robot-ip 192.168.6.102 --map office --relative 1.0 0.0 90
```

You can leave out `--map` if navigation is already running on the map you want.

On Windows PowerShell the commands are the same. A negative value works as it is, for example
`--relative 1.0 0.5 -90`.

### Options

| Option | Default | Meaning |
|---|---|---|
| `--robot-ip` | `192.168.6.102` | Navis address |
| `--http-port`, `--ws-port` | `8880`, `9090` | Navis ports |
| `--map NAME` | the map navigation is running on | map to navigate on; navigation is started on it if needed |
| `--goal X Y HEADING_DEG` | | goal pose on the map (use this or `--relative`) |
| `--relative FORWARD LEFT TURN_DEG` | | goal relative to the current pose (m, m, deg) |
| `--initial-pose X Y HEADING_DEG` | | re-localize the robot before driving |
| `--speed` | `0.3` | task speed in m/s, 0.1 to 0.5 |
| `--realtime` | off | send a real-time task instead of a stored task. Navis then uses its own speed and `--speed` is ignored |
| `--avoid-obstacles` | off | drive around obstacles (default: stop at them) |
| `--max-distance` | `5` | refuse goals farther away than this (m, at most 20) |
| `--tolerance` | `0.3` | position error allowed for PASS (m) |
| `--heading-tolerance` | `10` | heading error allowed for PASS (deg) |
| `--timeout` | 30 s + 3 × the drive time at `--speed` | cancel the task if it hasn't finished by then (s) |
| `--no-return` | off | don't offer to drive back to the start pose |
| `--theta-radians` | off | send headings in radians (default: degrees) |

## What happens

The script asks before anything that changes the robot's state. Answer `y` to go on, `s` to skip
the step, or `q` to quit. Skipping a safety question, such as whether the pose looks right, ends the run.

1. **Preflight.** It connects, checks that the map exists and reads its bounds, and checks that no
   mapping or recording is running.
2. **Navigation.** If navigation isn't running on the map, it asks to start it. Starting navigation
   loads the map and localization; the robot doesn't move. This can take up to 90 s. If navigation runs
   on a different map, it asks to stop that first. Navigation the script started is stopped again at
   the end.
3. **Initial pose** (only with `--initial-pose`): sends the pose and waits 3 s for localization.
4. **Localization check.** It prints the robot's pose on the map, the navigation status, the control
   mode and the fault code, and asks whether the pose matches the web UI. It stops if:
   - localization is lost;
   - the pose is outside the map;
   - another task is running;
   - the robot isn't standing still.
5. **Goal check.** The goal must be inside the map and at most `--max-distance` away.
6. **Drive.** It shows the start, the goal, the distance, the heading change, the speed and the obstacle
   mode, then asks before sending the task. By default it creates a temporary stored task called
   `waypoint_check_goal_<time>` with your speed and "stop at obstacles", runs it, and deletes it at the end.
   While driving it prints the status, the distance to go and the heading error every second.
7. **Result.** It prints the final pose, the errors and PASS or FAIL.
8. **Return** (optional): it offers to drive back to the start pose in the same way.

## Reading the output

Here is a run against the fake server:

```
Goal: from (+1.500, -2.000) m, heading +0.0 deg
  to   (+2.500, -1.500) m, heading -90.0 deg
  1.12 m, heading change -90.0 deg, 0.30 m/s, stop at obstacles

Drive to this pose (goal)? [y]es / [s]kip / [q]uit: y
    0.2 s  in progress  to go  1.12 m, heading error  -93.6 deg
    ...
    7.3 s  in progress  to go  0.03 m, heading error   -8.3 deg
  navigation result: completed after 8.0 s
  final pose:  (+2.475, -1.515) m, heading -89.0 deg
  error: 2.9 cm (tolerance 30 cm), heading +1.0 deg (tolerance 10 deg)
  path 1.09 m for 1.12 m straight line, peak speed 0.30 m/s
  => PASS
```

A goal **passes** only if all three hold:

- Navis reported the task as completed (`global_status` = completed);
- the final position is within `--tolerance` of the goal;
- the final heading is within `--heading-tolerance` of the goal heading.

The script exits with 0 if every drive passed and 1 otherwise.

Other things to look at:

- **Path length.** It is the distance driven. If it is much longer than the straight line, Navis took a
  detour or went around something.
- **Peak speed.** If it is clearly above the task speed, the script prints a warning. That means Navis
  doesn't honour the task speed.
- **Navigation result.** It is `cancelled`, `interrupted`, `abnormal (goal unreachable?)`, `localization
  lost` and so on when Navis gave up. The text Navis sent follows the status.

### Heading units

The Navis manual's task examples look like degrees, but this has not been confirmed on the robot. If the
robot reaches the right position but faces the wrong way, the script checks whether the final heading
matches the goal heading read in the other unit. If so, it prints:

```
  ! the final heading matches the goal heading read in the OTHER unit; use task_theta_in_degrees: false in config/navis.yaml (and try --theta-radians here)
```

To confirm, run again with `--theta-radians` and the same goal. If that passes, set
`task_theta_in_degrees: false` in `config/navis.yaml`, so stored tasks and the ROS services use
radians too.

The goal heading should differ clearly from the current heading, so a wrong unit shows up. A
90° turn works well. A goal with heading 0° looks the same in both units.

## Stopping and cleanup

- **Ctrl-C, `q`, an error or a timeout** cancels the running task (`/navis/cancel_task`) and waits for
  the robot to stand still. If it is still moving 5 s later, or the cancel couldn't be sent, the script
  says **STOP THE ROBOT**. Use the e-stop or the RC transmitter.
- If Navis reports localization lost while driving, the script cancels the task and stops.
- Temporary tasks are deleted at the end. If deleting one fails, the script prints the task name;
  delete it in the web UI.
- Navigation the script started is stopped at the end. Navigation that was already running is left
  alone.

The cancel is a request to Navis. **The e-stop and the RC transmitter are the real safety stop.**

## Logs

Every run writes `log/waypoint_check_<date>_<time>.csv`, with times in seconds since the script started:

| Column | `odom` rows | `status` rows |
|---|---|---|
| `x`, `y`, `yaw` | map pose (m, rad) | |
| `linear`, `angular` | velocity from `/odom` | |
| `status`, `text` | | `global_status` code and text, only when they change |

`log/` is not tracked by git, and `pixi run clean` deletes it. Copy logs you want to keep somewhere else.

## First run on a new robot

Several things about Navis have not been confirmed on the robot yet. Go step by step:

1. **Short and slow.** Start with `--relative 1.0 0 0 --speed 0.2 --no-return`.
2. **Completion.** Check that Navis reports the task as completed when the robot arrives. If the status
   stays `in progress` until the timeout, Navis signals arrival differently; note what `global_status`
   showed in the log.
3. **Speed.** Check that the peak speed stays near `--speed`. If it doesn't, Navis ignores the stored
   task's speed. Be careful with longer goals until that is understood.
4. **Heading units.** Add a turn, for example `--relative 1.0 0 90`, to settle them (see
   [Heading units](#heading-units)).
5. **Cleanup.** Check in the web UI that no `waypoint_check_*` task was left on the map.
6. **Real-time tasks.** Try `--realtime` only after stored tasks work. It uses Navis's own speed, which
   you can't limit from here.

## Trying it without the robot

The fake server simulates a very simple base that drives to task points. Run it in one terminal:

```bash
pixi run fake-navis                 # navigation already running on map "office"
```

and the script in another:

```bash
pixi run waypoint-check --robot-ip 127.0.0.1 --relative 1.0 0.5 -90
```

To see the heading-units warning, start the fake with `--theta-radians` and use a goal that turns.

The fake doesn't simulate obstacles, localization, acceleration or Navis's real planner. A pass
against the fake only shows that the script and the bridge work, not that the robot will.

## Automated tests

The same flow is covered without a robot in [`test/test_integration.py`](../test/test_integration.py).
These tests run with `pixi run test` and in CI:

| Test | Checks |
|---|---|
| `test_realtime_task_reaches_pose` | a real-time task drives the base to the goal (within 5 cm and 2°) and `global_status` goes from in progress to completed |
| `test_stored_task_reaches_pose_at_its_speed` | `set_task` + `run_task` reach the goal without exceeding the task speed, and `delete_task` removes the task |
| `test_cancel_stops_navigation` | `cancel_task` reports the task cancelled and stops the base |
| `test_task_rejected_without_navigation` | a task is refused while navigation is off |

## Troubleshooting

| Message | Likely cause |
|---|---|
| `no websocket connection to Navis` | wrong `--robot-ip` or `--ws-port`, or the robot is not reachable |
| `map 'x' not found` | typo in `--map`; the message lists the maps on the robot |
| `no map pose on /odom` | the robot is not localized; use `--initial-pose` or set the pose in the web UI |
| `Navis reports localization lost` | as above |
| `another task is in progress` | cancel it in the web UI or with `ros2 service call /navis/cancel_task std_srvs/srv/Trigger` |
| `Navis did not report the task in progress within 10 s` | Navis accepted the request but didn't start the task; check the web UI and the robot status |
| `the task did not finish within N s` | the robot was blocked (it stops at obstacles by default) or never reported completion |
| result `abnormal (goal unreachable?)` | the goal is in an obstacle or unknown space on the map |
