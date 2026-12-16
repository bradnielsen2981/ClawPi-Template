# Plan: routines and behaviours ported from the Hiwonder startup programs

The Hiwonder programs that used to start on boot (see `ros2_ws/src/bringup/launch/bringup.launch.py`, most now
commented out) are rebuilt here as routines and behaviours inside the web app. They use the app's own camera
detectors and interfaces instead of separate ROS nodes. Write new code with the app's interfaces; use the Hiwonder
code only to look up tuning values (speeds, PID gains, servo limits).

- **Routine** (`interfaces/robot_routines/`): one job in the foreground, with a time limit. Only one runs at a
  time, and Stop ends it. Started with `ROBOT.start_routine('name', ...)`.
- **Behaviour** (`interfaces/robot_behaviours/`): runs in the background on its own thread, on top of any
  routine. Turned on with `ROBOT.add_behaviour('name', ...)`. Best for cheap sensors (lidar, line sensors).
  A behaviour that needs pose, hand or expression detection keeps that heavy model running all the time.

---

## Phase 0: groundwork (do first, makes every later step smaller)

### 0.1 Shared routine helpers (`robot_routines/routine_tools.py`)
Every routine repeats the same setup, loop check and cleanup (see `face_tracking.py`). Add:
- `using_detectors(robot, *names)`: a context manager that turns the detectors on and, when finished, puts back
  exactly what was on before (uses `CAMERA.get_detectors()` / `set_detectors()`).
- `routine_running(robot, name, endtime)`: the loop check. It returns False when stopped and handles
  `pause_for_behaviour`, including adding the pause to the time limit. Each loop then becomes
  `while routine_running(...):`.
- `clamp(value, low, high)` and a small `PID` class (proportional gain, and optionally integral and derivative
  gains), shared by the tracking routines.

**Done when:** `face_tracking.py` is rewritten to use these helpers and behaves the same.

### 0.2 Dashboard: Routines and Behaviours menus
At the moment each routine needs its own Flask route and button (`/start_face_tracking`). Replace that with:
- **`/start_routine`** (POST `name` plus settings as JSON) → `ROBOT.start_routine(name, **settings)`. Only names
  in `ROBOT.ROUTINES` are accepted.
- **`/set_behaviour`** (POST `name`, `on`, settings) → `add_behaviour` / `remove_behaviour`. Only names in
  `BEHAVIOURS` are accepted.
- **Dashboard:** a **Routines** dropdown (pick one, then Start) and a **Behaviours** dropdown with a checkbox
  for each, kept in step with what is running by the existing `/sensor_data` poll (it already returns
  `routine` and `behaviours`).
- Keep the **Track face** button as a shortcut.

**Done when:** every routine and behaviour registered in the two `__init__.py` files appears on the dashboard
with no extra code.

### 0.3 Check the hardware directions once
Write down the results at the top of `routine_tools.py`:
- **Lidar:** does angle 0 point straight ahead on the ClawPi, and is 90 its left? Put a box in front of the
  robot, then to its left, and read `get_distance_ahead()` and `get_distance_left()`.
- **Sideways and turning:** which direction do `move_sideways('left')` and a positive `angular_z` actually go?
- **Claw:** the open, closed, raised and lowered values for `set_claw` and `set_lift`, and whether
  `pick_up()` / `put_down()` grip a 3 cm block.

---

## Phase 1: cheap and protective (lidar and line sensors only, no camera models)

### 1.1 Behaviour `avoid_obstacles` (from `lidar_controller` mode 1)
- **File:** `robot_behaviours/avoid_obstacles.py`
- **Settings:** `distance=0.25` (m), `width=60` (degrees of the front arc), `action='stop'` or `'steer'`
- **Logic:** checks 20 times a second, only while `robot.is_active`, and only when the robot is moving forward
  (the commanded velocity has linear x > 0). If `LIDAR.is_clear(distance, 0, width)` is False:
  - `stop`: take movement control, stop, then `interrupt_routine` (the routine pauses and carries on when the
    way is clear).
  - `steer`: also turn toward `get_clearest_direction()` until the front arc is clear.
- **Watch out for:**
  - Never block reversing away from something.
  - Allow up to 1 s for the lidar to start (the `LIDAR` property starts it).
  - Don't let `move_toward_colour_detected` and later routines fight with it.
- **Done when:** driving at a wall with the dashboard's hold buttons stops the robot short of it, and a
  routine paused by it carries on once the wall is moved.

### 1.2 Routine `follow_line_sensors` (from `line_infrared_following`)
- **File:** `robot_routines/follow_line_sensors.py`
- **Settings:** `timelimit=60`, `speed=0.15`, `at_junction='stop'`, `'straight'`, `'left'` or `'right'`,
  `mode='dark_line'`
- **Logic:**
  - Steer in proportion to `get_line_position()`, from -1 to 1.
  - Slow down when the line is near the edge of the sensors.
  - On `is_junction()`, confirmed over 3 or more readings in a row: carry out `at_junction`. Hiwonder's values
    for the turn are `TURN_DURATION` 3.5 s and `TURN_SPEED` -1.45, from `line_infrared_following.py`.
  - If the line is lost: creep forward for 0.5 s, then sweep left and right, then stop.
- **Conflicts:** it can't run with `stay_within_quadrant`, which treats any line as a boundary. Refuse to start,
  or switch that behaviour off while running.
- **Done when:** it does one lap of a taped loop at 0.15 m/s and stops at a crossing.

### 1.3 Routine `wander` (from `lidar_controller` mode 1)
- **File:** `robot_routines/wander.py`
- **Settings:** `timelimit=60`, `speed=0.15`, `distance=0.35`
- **Logic:** drive forward. When the front arc is blocked, turn toward `get_clearest_direction()`, at a reduced
  forward speed like Hiwonder (`speed / 6`). If both sides are blocked, turn about 180°.
- **Done when:** it roams a room for 60 s without touching anything.

### 1.4 Routine `follow_nearest` (from `lidar_controller` mode 2)
- **File:** `robot_routines/follow_nearest.py`
- **Settings:** `timelimit=60`, `keep_distance=0.4`, `max_speed=0.2`, `search_width=120`
- **Logic:**
  - Find the nearest point in the front `search_width` with `LIDAR.get_nearest`.
  - Turn toward its angle (PID on the angle) and drive to hold `keep_distance` (PID on the distance).
  - If nothing is within 1.5 m, stop and wait.
- **Done when:** it follows a person's legs or a box pulled along at walking pace.

### 1.5 Routine `guard` (from `lidar_controller` mode 3)
- **File:** `robot_routines/guard.py` (a routine, because it drives the wheels while there's no task)
- **Settings:** `timelimit=120`, `radius=0.8`
- **Logic:** stay in place. When something comes within `radius`, rotate to face it with `rotate_degrees`. It
  could also beep and show an `angry` face on the LCD.
- **Done when:** it turns to face a person walking round it.

---

## Phase 2: camera routines on existing detectors

### 2.1 Routine `follow_colour` (from `object_tracking`)
- **File:** `robot_routines/follow_colour.py` (extend, don't copy, `move_toward_colour_detected`)
- **Settings:** `colour='red'`, `timelimit=60`, `keep_area=0.08` (the fraction of the picture the blob should
  fill, which sets how close the robot stays), `use_camera=True`
- **Detector:** `detect_colour` with just that colour
- **Logic:**
  - Turn the wheels to centre the blob. Hiwonder's starting gains are `pid_yaw` 0.006 and `pid_dist` 0.002 in
    `object_tracking.py`.
  - Drive forward or back to hold `keep_area`.
  - If the blob is lost, stop. After 2 s, slowly rotate to search.
  - Optionally use `use_camera` to also tilt the camera, like `face_tracking`.
- **Done when:** it follows a red ball pushed slowly around the floor.

### 2.2 Routine `follow_line_camera` (from `app/line_following`)
- **File:** `robot_routines/follow_line_camera.py`
- **Settings:** `timelimit=60`, `colour='black'`, `speed=0.15`, `stop_distance=0.25`
- **Detector:** `detect_line` with `set_line_detection_colour(colour)`
- **Logic:**
  - Tilt the camera down: the `look_down` route already exists, and Hiwonder's camera position on entering is
    `ENTER_POSE`.
  - Steer from `angle` and `offset`.
  - Stop while the lidar shows an obstacle closer than `stop_distance`, like Hiwonder's version.
  - Stop at a `crossing` if asked.
- **Done when:** it follows a coloured tape line, including gentle curves.

### 2.3 Routine `pose_control` (from `body_control`)
- **File:** `robot_routines/pose_control.py`
- **Settings:** `timelimit=120`, `speed=0.2`
- **Detector:** `detect_pose`
- **Logic:** map gestures to short moves (0.5 s each, so losing the person stops the robot):

  | Gesture | Move |
  |---|---|
  | `left_arm_up` | Slide to the person's left (the robot's right) |
  | `right_arm_up` | Slide to the person's right (the robot's left) |
  | `both_arms_up` | Forward |
  | `arms_out` | Back |
  | No gesture | Stop |

  Hiwonder's version slides at ±0.3 m/s sideways and 0.3 m/s forward and back.
- **Done when:** someone 2 m away can drive the robot with arm signals.

### 2.4 Behaviour `fall_alert` (from `fall_down_detect`)
- **File:** `robot_behaviours/fall_alert.py`
- **Settings:** `hold_seconds=2`, `say=True`
- **Detector:** turns on `detect_pose` itself and leaves it on. Note the CPU cost in the docstring.
- **Logic:** if `fallen` is seen continuously for `hold_seconds`: beep three times, show a `crying` face on the
  LCD, and say "Are you all right?" through `SOUND`. Wait 10 s before it can alert again. It doesn't move the
  wheels, so it works even while the robot is idle.
- **Done when:** lying down in view sets it off once, and standing up resets it.

---

## Phase 3: routines on the new detectors (hand, expression)

### 3.1 Routine `hand_control` (from `arm_hand_control`)
- **File:** `robot_routines/hand_control.py`
- **Settings:** `timelimit=120`, `track_camera=True`, `claw_from='gesture'` or `'pinch'`
- **Detector:** `detect_hand`
- **Logic:**
  - The camera pans and tilts to follow the nearest hand's `centre`, reusing the `face_tracking` approach
    (move part of the way, then wait for a fresh picture).
  - Claw: with `gesture`, `open_palm` opens it and `fist` closes it. With `pinch`, `set_claw(1 - pinch)` gives
    proportional control.
  - Arm lift: `thumbs_up` raises it and `thumbs_down` lowers it.
  - `victory` ends the routine.
- **Done when:** someone can open and close the claw with their hand and the camera keeps the hand in view.

### 3.2 Behaviour `mirror_expression` (new)
- **File:** `robot_behaviours/mirror_expression.py`
- **Detector:** `detect_expression` (kept on)
- **Logic:** when an expression is newly seen, show the matching LCD face, at most one change per 2 s:

  | Expression | LCD face |
  |---|---|
  | `smile` | `happy` |
  | `left_wink` or `right_wink` | `wink` |
  | `pucker` | `cute` |
  | `eyes_closed` held 3 s | `sad` |

  It doesn't move the robot. This is the place to tune `THRESHOLDS` in `detect_expression.py` against real faces.
- **Done when:** smiling at the robot makes it smile back within half a second.

### 3.3 Behaviour `stop_on_palm` (new, a safety feature)
- **File:** `robot_behaviours/stop_on_palm.py`
- **Detector:** `detect_hand` (kept on)
- **Logic:** while `robot.is_active`, an `open_palm` held for 0.5 s stops the routine, the same as the
  dashboard's Stop. Low cost if `detect_hand` is already on for another reason.
- **Done when:** holding up a palm stops `wander` or `follow_colour`.

---

## Phase 4: the full pick-up demo (from `color_track_pick`)

### 4.1 Routine `pick_up_colour`
- **File:** `robot_routines/pick_up_colour.py`
- **Settings:** `colour='red'`, `timelimit=90`
- **Detector:** `detect_colour`
- **Steps:**
  1. Scan by panning the camera from side to side. Hiwonder's sweep runs from `YAW_SCAN_START` 650 to
     `YAW_SCAN_END` 2250 µs.
  2. Turn the robot to face the block, then `follow_colour`-style approach until the block reaches a set area
     and position low in the picture. Calibrate these in Phase 0.3.
  3. Lower and open the claw, creep forward the last few centimetres, close it, and lift.
  4. Check the grip: the colour should now sit in a known spot in the picture, or retry once.
- **Done when:** it picks up a 3 cm block placed anywhere within 1 m in front of it, 4 times out of 5.

### 4.2 Routine `place_near_person`
- **File:** `robot_routines/place_near_person.py`
- **Detectors:** `detect_face`, then lidar for the distance
- **Logic:** rotate until a face is centred, drive until the lidar reads 0.4 m ahead, then `put_down()`, or hold
  the claw out and open it when `detect_hand` sees an open palm near it.
- **A task in `robot.py`** chains them: `pick_up_colour` → `place_near_person`, which also makes it a voice
  command.

---

## Not ported
- **Voice and large-model programs** (`vocal_detect`, `tts_node`, `agent_process`, `llm_agent_progress`,
  `lm_app`): `voiceagentinterface` covers these.
- **`joystick_control`**: if wanted, it becomes a gamepad input interface that feeds `hold_action`, not a routine.
- **`app/hand_gesture`** (moving the robot by drawing shapes with a fingertip): low value. Do it last, if at all.

## Every new routine or behaviour also needs
1. Registering:
   - a routine: import it in `robot_routines/__init__.py`, add it to the `Routines` class and to the `ROUTINES`
     list (this makes it a voice command too);
   - a behaviour: add it to `BEHAVIOUR_CLASSES`.
2. A docstring with its settings, written the way the existing routines' docstrings are.
3. Clean-up in `finally`: stop the wheels, put the detectors back, `stop_routine()`. On a crash,
   `emergency_shutdown`, as in `face_tracking`.
4. A test on the robot with `avoid_obstacles` switched on, once that exists.

## Order and rough size
| Step | Items | Size |
|---|---|---|
| Phase 0 | Helpers, dashboard menus, direction checks | 1 session |
| Phase 1 | `avoid_obstacles`, `follow_line_sensors`, `wander`, `follow_nearest`, `guard` | 1-2 sessions |
| Phase 2 | `follow_colour`, `follow_line_camera`, `pose_control`, `fall_alert` | 1-2 sessions |
| Phase 3 | `hand_control`, `mirror_expression`, `stop_on_palm` | 1 session, plus tuning with a person |
| Phase 4 | `pick_up_colour`, `place_near_person` and the task | 1-2 sessions, mostly calibrating the grab |
