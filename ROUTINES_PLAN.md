# Plan: routines and behaviours ported from the Hiwonder startup programs

The Hiwonder programs that used to start on boot (see `ros2_ws/src/bringup/launch/bringup.launch.py`, most now
commented out) are rebuilt here as routines and behaviours inside the web app. They use the app's own camera
detectors and interfaces instead of separate ROS nodes. Write new code with the app's interfaces; use the Hiwonder
code only to look up tuning values (speeds, PID gains, servo limits).

| Layer | Question it answers | Example |
|---|---|---|
| **Routine** (`robot_routines/`) | How do I do one action? | `move_direction_until_detection` |
| **Goal behaviour** (`robot_behaviours/`) | What steps achieve the goal? | `automated_search`: search, approach, grab, return |
| **Background behaviour** (`robot_behaviours/`) | When should I take over? | Avoid obstacles, stay inside the lines |

- **Routine:** one action in the foreground, with a time limit. Only one runs at a time, and Stop ends it. It can be
  called by a behaviour, the voice agent or the dashboard.
- **Behaviour:** checked many times a second by the behaviour manager (0.2). When several want the wheels, the most
  important one gets them. A behaviour that needs pose, hand or expression detection keeps that heavy model running
  all the time, so cheap sensors (lidar, line sensors) are best.

---

## Phase 0: groundwork (do first, makes every later step smaller)

Build and test it on the robot in three stages, committing after each one, so the app always works:
- **Stage A, safe control of one run:** 0.1, 0.3 and 0.6, plus the hardware checks in 0.7.
  *Written, and passing `python3 -m unittest discover tests` with a pretend robot. Still to do: the test on the real
  robot, and 0.7.* A small bar with Pause, Resume and Stop shows on the page while something runs, on pages without
  the Robot Tester card (0.5).
- **Stage B, the card in Routines mode:** 0.4, and 0.5 without the Behaviours mode.
  *Written, and passing the tests. Still to do: the test on the real robot.* The folder reading is in
  `interfaces/codefinder.py`.
- **Stage C, behaviours:** 0.2, then the card's Behaviours mode.
  *Written, and passing the tests. Still to do: the test on the real robot.* The manager is in
  `interfaces/behaviourmanager.py`.

### 0.1 Fix: Stop must end the whole task
Now, if a task calls two routines in a row, Stop ends the first but the second can still start and drive.
- Each run started by `_start_worker` gets its own "cancelled" flag, set by Stop.
- `set_routine()` raises `RunCancelled` when the run that called it has been cancelled, and wheel commands from a
  cancelled run are ignored, even if its code is still going. Its clean-up mustn't disturb the run that replaced it
  either: `stop_routine()` and putting detectors back do nothing once a newer run has started.
- `RunCancelled` is a `BaseException`, so a routine's `except Exception` doesn't treat Stop as a crash and shut the
  robot down.

**Done when:** pressing Stop during the first of two routines in a task means the second never moves the robot.

### 0.2 Behaviour manager
Replaces one thread per behaviour with one manager that decides who is in control:
- **Manager thread:** each frame, asks every behaviour that is on a quick `wants_control()`, most important first.
  It logs a warning when a check is slow, because a slow check holds up all the others.
- **Action:** the winner's `act()` runs on its own thread, so it may take seconds and can call routines.
  Only one has the wheels. When a more important behaviour wants control, the wheels stop, the current `act()` is
  cancelled as in 0.1, and it gets another turn later. The new one starts after at most 0.6 s (a routine can be
  waiting 0.5 s for a camera frame), even if the old code hasn't finished, so a student's loop that never checks can't
  block a safety behaviour.

Rules:
- **Order of importance:** manual driving, then safety behaviours, then voice commands, then goal behaviours. The
  order of the behaviours themselves is chosen on the dashboard (0.5); each has a sensible default `priority`
  (1 = most important).
- **Once in control, a behaviour keeps the wheels until its `act()` ends** or a more important one wants them. So
  `wants_control()` only has to notice the problem, and `act()` has to finish dealing with it.
- **Spoken commands** join in just above the first goal behaviour. A spoken move that is interrupted is dropped. A goal
  started by voice carries on afterwards.
- **`act()` starts again from the top** after being interrupted, so a behaviour keeps its progress on `self`
  (e.g. `self.holding_block`). Its time limit counts from Play, not from the latest restart, or it might never end.
- **Behaviours that don't use the wheels** (`uses_wheels = False`, e.g. `fall_alert`) run alongside the one in
  control instead of competing with it. Each runs its `act()` on its own thread, because speaking or beeping takes
  seconds and would hold up the safety checks.
- Behaviours only act between Play and Stop.

Convert `stay_within_quadrant` to the new methods. `automated_search` already has its steps in `act()`, so it only
needs a low priority and a `wants_control()` that is always True until it finishes. It is empty (students fill it in),
so test with a small example behaviour,
`explore`, which drives forward until something is detected and then turns.

**Done when:** with `explore` on as well, a boundary line interrupts it, the robot backs off and turns, and
`explore` then starts again. Test the priority rules first with a pretend robot, without hardware.

### 0.3 Pause and resume
- `ROBOT.pause()` stops the wheels and holds everything where it is. `ROBOT.resume()` carries on. Time spent paused
  doesn't count toward a time limit.
- While paused, wheel commands from the paused run are ignored, so it can't fight the person driving, even if its code
  doesn't check for the pause.
- Routines wait inside their loop check (`routine_running`, 0.6). `move()` and `rotate_degrees()` also wait, so
  pausing halfway through a 2 second move leaves the rest of the move to finish.
- **Manual driving pauses:** holding a dashboard drive button calls `pause()` instead of stopping the task. Letting go
  does NOT resume: someone has to press Resume, so the robot never drives off unexpectedly.
- Drive buttons also work while a behaviour is manoeuvring (now they are ignored). This means boundary and obstacle
  protection is off during manual driving.
- A routine that depends on where the robot is may find things have moved after a manual drive.

**Done when:** pausing, driving the robot by hand and pressing Resume carries on with the same routine or behaviours.

### 0.4 Find routines and behaviours by reading their folders
The two `__init__.py` files scan their folder instead of keeping a list by hand:
- **Routine:** a file `follow_colour.py` containing a function `follow_colour`. Files without a function of the same
  name (`routine_tools.py`) are skipped.
- **Behaviour:** any `Behaviour` subclass with a `name`.
- **Settings** are read from the function's arguments and defaults (from `setup()` for a behaviour), and the
  description from its docstring. `describe_function()` in `voiceagentinterface.py` already does most of this, so
  move it somewhere both can use.
- **A file with a mistake in it** must not stop the app: it is left out, and its error and line number are reported.
- **Reload:** files can be read again without restarting the app, but only while nothing is running. This also
  refreshes the voice commands.

**Done when:** a new file dropped into either folder appears after Reload with no other edits, and a file with a
syntax error shows its error while everything else still works.

### 0.5 Dashboard card: Robot Tester
In the left column under the camera, so the picture can be watched while testing
(`templates/parts/tester_card.html`, `static/js/tester_card.js`, `routes/tester.py`).

```
+- Robot Tester ------------ [ Routines | Behaviours ] -+
|  ROUTINES MODE                                        |
|  Routine   [ move_toward_colour_detected  v ]         |
|  Drives toward a colour seen by the camera...         |
|  colour [ red ]   timelimit [ 5 ]   mode [ turning ]  |
|                                                       |
|  BEHAVIOURS MODE                 most important first |
|  1 [x] stay_within_quadrant      [up] [down] settings |
|  2 [x] automated_search          [up] [down] settings |
|  - [ ] avoid_obstacles                                |
|                                                       |
|  [ Play ]  [ Pause ]  [ Resume ]             [Reload] |
|  In control: stay_within_quadrant (line seen)         |
+-------------------------------------------------------+
```

- **Mode switch:** Routines or Behaviours, one at a time. Switching mode stops whatever is running. No behaviours run
  in Routines mode, so a routine is tested by itself, without boundary or obstacle protection.
- **Routines mode:** choose one; its settings appear with their defaults filled in.
- **Behaviours mode:** tick the ones to use and put them in order with the up and down buttons (easier than dragging on
  a tablet). Show a warning when a goal behaviour is placed above a safety one. The choices and order are remembered
  in that browser.
- **Buttons:**

  | State | Play | Pause | Resume |
  |---|---|---|---|
  | Stopped | on | off | off |
  | Running | off | on | off |
  | Paused (by the button or by manual driving) | off | off | on |

  The red Stop button on the Movement card ends the run and returns to Stopped. Closing the browser doesn't stop it.
- **Status line:** what is in control and why, or why it is paused ("Paused: manual driving").
- **Files with errors** are listed on the card with the line number.
- **Routes:** `GET /tester/list`, and POST `/tester/play`, `/tester/reload`, `/pause`, `/resume` and `/stop`. Only
  names found in the folders are accepted, and settings are checked against the function's arguments. The card's state
  is added to the `/sensor_data` poll, so every open browser shows the same thing.
- Replaces `/start_face_tracking`. `/start_automated_search` stays in `routes/student.py` as an example route.

**Done when:** every routine and behaviour in the two folders can be played, paused and resumed from the card, and
changing the order of two behaviours changes which one wins.

### 0.6 Shared routine helpers (`robot_routines/routine_tools.py`)
Every routine repeats the same setup, loop check and cleanup (see `face_tracking.py`). Add:
- `using_detectors(robot, *names)`: a context manager that turns the detectors on and, when finished, puts back
  exactly what was on before (uses `CAMERA.get_detectors()` / `set_detectors()`).
- `routine_running(robot, name, endtime)`: the loop check. It returns False when stopped and waits while paused,
  adding the pause to the time limit. Each loop then becomes `while routine_running(...):`. It replaces
  `pause_for_behaviour`. Build this together with 0.3, which needs it.
- `clamp(value, low, high)` and a small `PID` class (proportional gain, and optionally integral and derivative
  gains), shared by the tracking routines.

**Done when:** the three existing routines use these helpers and behave the same.

### 0.7 Check the hardware directions once
Run `tests/check_directions.py` (the robot moves) and write down the results at the top of `routine_tools.py`:
- **Lidar:** does angle 0 point straight ahead on the ClawPi, and is 90 its left? Put a box in front of the
  robot, then to its left, and read `get_distance_ahead()` and `get_distance_left()`.
- **Sideways and turning:** which direction do `move_sideways('left')` and a positive `angular_z` actually go?
- **Claw:** the open, closed, raised and lowered values for `set_claw` and `set_lift`, and whether
  `pick_up()` / `put_down()` grip a 3 cm block.

---

## Phase 1: cheap and protective (lidar and line sensors only, no camera models)

### 1.1 Behaviour `avoid_obstacles` (from `lidar_controller` mode 1)
- **File:** `robot_behaviours/avoid_obstacles.py`
- *Written, and passing the tests (with a pretend robot driving round a pretend room). Still to do: the test on the
  real robot.*
- **Settings:** `distance=35` (cm from the lidar), `width=60` (degrees of the front arc), `action='steer'` or `'stop'`.
  25 cm was too close: scans come about 6 times a second, and the claw is in front of and below the lidar.
- **Logic:** `wants_control()` is True when something is closer than `distance` in the front arc and the robot is
  driving forward, or when the lidar has stopped giving readings. `act()` lasts until the way is clear, and does one of:
  - `stop`: stop and wait. The behaviour it interrupted starts again once the way is clear. At a wall that is never,
    so `steer` is the better choice with a goal behaviour.
  - `steer`: turn toward `get_clearest_direction()`, up to 120 degrees each way, or behind if there is nothing there.
    Wait if the robot is closed in.
- **Watch out for:**
  - Reversing is never blocked, but reversing and sliding sideways aren't protected either.
  - The lidar is started before anything may drive. Without it the behaviours don't play.
  - A goal that drives right up to something (`move_toward_colour_detected`, and picking up in Phase 4) needs a smaller
    `distance`, or this turned off.
- **Done when:** a goal behaviour driving at a wall is turned away short of it and carries on. With `action='stop'` it
  waits, then starts again once the wall is moved.
  (It doesn't act during manual driving, see 0.3.)

### 1.2 Routine `follow_line_sensors` (from `line_infrared_following`)
- **File:** `robot_routines/follow_line_sensors.py`
- *Written, and passing the tests (with a pretend robot on pretend tape). Still to do: the test on the real robot,
  which may need `CURVE`, `FORWARD_DISTANCE` and the turn angles at the top of the file adjusting.*
- **Settings:** `timelimit=60`, `speed=0.15`, `at_junction='stop'`, `'straight'`, `'left'` or `'right'`,
  `mode='dark_line'`
- **Logic:**
  - Steer in proportion to the line's position, from -1 to 1, and slow down when it is near the edge of the sensors.
  - On a junction, confirmed over 3 readings in a row: carry out `at_junction`. To turn, it drives on until its middle
    is over the junction, then turns until the middle sensors see the next line. (Hiwonder does the same.)
  - If the line is lost: creep forward for 0.5 s if it was in the middle, then look up to 90 degrees to the side it
    went off to, then the other side, then stop. The result says why it ended.
- **Watch out for:**
  - A square corner looks like a junction, so a loop needs curved corners, or `at_junction='left'` or `'right'`.
  - In the air the sensors see dark, so it sees a junction at once. It can't be tested with the wheels off the floor.
- **Conflicts:** it can't run with `stay_within_quadrant`, which treats any line as a boundary. It refuses to start.
- **Done when:** it does one lap of a taped loop at 0.15 m/s and stops at a crossing.

### 1.3 Routine `wander` (from `lidar_controller` mode 1)
- **File:** `robot_routines/wander.py`
- *Written, and passing the tests (with a pretend robot driving round a pretend room). Still to do: the test on the
  real robot.*
- **Settings:** `timelimit=60`, `speed=0.15`, `distance=40` (cm from the lidar)
- **Logic:** drive forward. When the front arc is blocked, stop and turn toward `LIDAR.get_way_out()`: the most open
  direction up to 120 degrees each way, or behind if there is nothing there. Wait if the robot is closed in. It turns on
  the spot instead of creeping forward like Hiwonder, which leaves more room for the claw. `avoid_obstacles` uses the
  same `get_way_out()`.
- **Compared with `explore`:** `explore` is a small example behaviour that always turns by the same angle. `wander` is a
  routine, so any behaviour can call it, and it chooses where to turn.
- **Done when:** it roams a room for 60 s without touching anything.

### 1.4 Routine `follow_nearest` (from `lidar_controller` mode 2)
- **File:** `robot_routines/follow_nearest.py`
- *Written, and passing the tests (with a pretend robot following a moving box). Still to do: the test on the real
  robot, which may need `TURN_KP` and `DRIVE_KP` at the top of the file adjusting.*
- **Settings:** `timelimit=60`, `keep_distance=40` (cm from the lidar), `max_speed=0.2`, `search_width=120`
- **Logic:**
  - Find the nearest point in the front `search_width` with `LIDAR.get_nearest`.
  - Turn toward its angle (PID on the angle) and drive to hold `keep_distance` (PID on the distance). Only turn, without
    driving, until it is within 45 degrees of straight ahead.
  - Back away if it comes too close, unless there is something within 30 cm behind.
  - If nothing is within 1.5 m, stop and wait.
- **Watch out for:**
  - It can't tell a person from a wall or furniture. It follows whatever is nearest.
  - With `avoid_obstacles` playing, `keep_distance` has to be more than that behaviour's `distance`.
- **Done when:** it follows a person's legs or a box pulled along slowly. (Its top speed, 0.3 m/s, is well below
  walking pace.)

### 1.5 Routine `guard` (from `lidar_controller` mode 3)
- **File:** `robot_routines/guard.py` (a routine, because it drives the wheels while there's no task)
- *Written, and passing the tests (with a pretend robot and a box moving round it). Still to do: the test on the real
  robot.*
- **Settings:** `timelimit=120`, `radius=80` (cm from the lidar), `alarm=True`
- **Logic:** stay in place. When something comes within `radius`, in any direction, beep, light the LEDs red, show
  the `evil` face (the LCD has no `angry` one) and turn to face it, steering all the time (PID on the angle) so that it
  keeps up with something moving. The alarm ends once nothing has been close for 1 s.
- **Watch out for:** walls and furniture within `radius` count too. Use an open space or a smaller `radius`.
- **Done when:** it turns to face a person walking round it.

---

**Where we are (20 December 2026):** all of Phase 1 is written and passes the tests with a pretend robot. Next: test it
on the real robot, `guard` first (it only turns on the spot, and shows whether the lidar's left and right are correct),
then `follow_nearest`, `wander`, `avoid_obstacles` and `follow_line_sensors`.

**22 December 2026:** Phase 2 started before the robot tests, as asked. 2.1 `follow_colour` is written and passes
the tests with a pretend robot, and so are 2.2 `follow_line_camera`, 2.3 `pose_control` and 2.4 `fall_alert`: all of Phase 2 is written.
All of Phase 3 is written too: 3.1 `hand_control`, 3.2 `mirror_expression` and 3.3 `stop_on_palm`.
All of Phase 4 is written too: 4.1 `pick_up_colour` and 4.2 `place_near_person`, chained by the `deliver_colour`
goal, with Hiwonder's numbers until they are calibrated on the robot. **Every item in the plan is now written.**
Next: the tests on the real robot, starting with `guard` and the 0.7 direction and claw checks.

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
- *Written, and passing `tests/test_follow_colour.py` with a pretend robot and camera. Still to do: the test on the
  real robot.* It goes by the square root of the area, which changes evenly with distance, and won't drive forward
  while the blob is cut off at the bottom of the picture (it is nearer than it looks). It backs away only when the
  lidar shows room behind. Gains to tune on the robot: `TURN_KP`, `DRIVE_KP`, `SEARCH_TURN`.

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
- *Written, and passing `tests/test_follow_line_camera.py` with a pretend robot and camera. Still to do: the test on
  the real robot.* The camera tilts to -18 degrees (Hiwonder's `ENTER_POSE`, servo 1 at 1300) and goes back when it
  finishes. Steering is Hiwonder's: 1.1 times the line's angle, slowing down on sharp bends. It ends with 'line lost'
  after 2 s without the line. `stop_at_crossing` is off by default, because crossings come from straight edges
  anywhere in the picture (floor tiles too); it stops about 0.25 m before one, the nearest floor the camera sees.
  `stop_distance=0` follows without the lidar.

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
- *Written, and passing `tests/test_pose_control.py` with a pretend robot and camera. Still to do: the test on the
  real robot.* It reads the nearest person's own gestures, not the sticky top-level list, so it stops within 0.5 s of
  an arm coming down. A signal has to show in 2 pictures in a row before it moves. With the lidar running it won't
  move toward anything closer than 0.35 m (the person included). Which way the sideways moves go is still to check
  (0.7).

### 2.4 Behaviour `fall_alert` (from `fall_down_detect`)
- **File:** `robot_behaviours/fall_alert.py`
- **Settings:** `hold_seconds=2`, `say=True`
- **Detector:** turns on `detect_pose` itself and leaves it on. Note the CPU cost in the docstring.
- **Logic:** if `fallen` is seen continuously for `hold_seconds`: beep three times, show a `crying` face on the
  LCD, and say "Are you all right?" through `SOUND`. Wait 10 s before it can alert again. It doesn't use the
  wheels (`uses_wheels = False`), so it runs alongside whatever is in control.
- **Done when:** lying down in view sets it off once, and standing up resets it.
- *Written, and passing `tests/test_fall_alert.py` with a pretend robot and camera. Still to do: the test on the
  real robot.* It re-arms only when the person is seen not lying down: losing sight of someone on the floor doesn't
  count as them getting up. It speaks with `force=True`, so the alert is heard even with the voice switched off.
  It adds `fallen` to the pose detector's gestures if something (e.g. `pose_control`) left it out.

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
- *Written, and passing `tests/test_hand_control.py` with a pretend robot and camera. Still to do: the test on the
  real robot.* Changed from the plan: `pinch` uses `set_claw(pinch)`, so the claw copies the fingers (touching =
  closed). A signal has to show in 3 pictures in a row, and holding it is obeyed once. The claw and lift are sent
  without waiting, and stay where they are at the end. The claw values (0.7) are still to check.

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
- *Written, and passing `tests/test_mirror_expression.py` with a pretend robot and camera (it smiles back in about
  0.2 s there). Still to do: the test on the real robot, and tuning `THRESHOLDS`: play it with `log_scores=True`
  and read the smile, blink and pucker scores in `logs/robot.log`.* A wink counts before a smile made at the same
  time. A held expression is shown once, and again only after the person has stopped making it.

### 3.3 Behaviour `stop_on_palm` (new, a safety feature)
- **File:** `robot_behaviours/stop_on_palm.py`
- **Detector:** `detect_hand` (kept on)
- **Logic:** `uses_wheels = False`. An `open_palm` held for 0.5 s stops everything, the same as the
  dashboard's Stop. Low cost if `detect_hand` is already on for another reason.
- **Done when:** holding up a palm stops `wander` or `follow_colour`.
- *Written, and passing `tests/test_stop_on_palm.py` with a pretend robot and camera, including stopping a `wander`
  that joined the playing behaviours. Still to do: the test on the real robot.* To protect a routine, play
  `stop_on_palm` first and then start the routine, so it joins in. Any hand counts, not only the nearest. It beeps
  once and calls `stop_task()`.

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
     and position low in the picture. Calibrate these in Phase 0.7.
  3. Lower and open the claw, creep forward the last few centimetres, close it, and lift.
  4. Check the grip: the colour should now sit in a known spot in the picture, or retry once.
- **Done when:** it picks up a 3 cm block placed anywhere within 1 m in front of it, 4 times out of 5.
- *Written, and passing `tests/test_pick_up_colour.py` with a pretend robot, camera and claw. Still to do: the test
  on the real robot, and calibrating `PICK_Y`, `AIM_X`, `GRIP_BLOCK` and `LIFT_HOLD` there.* The numbers are
  Hiwonder's from `example/color_track_pick` (camera tilt -18, aim 40 px right of centre, grab at 365 px down,
  gripper 1700, arm 1700). Changed from the plan, following Hiwonder: the claw is lowered and opened before the
  approach and closes when the block reaches `PICK_Y`, with no creep forward. The grip check counts a block still
  low in the picture as a miss, because where a held block shows hasn't been measured. Turn `avoid_obstacles`
  off while it runs.

### 4.2 Routine `place_near_person`
- **File:** `robot_routines/place_near_person.py`
- **Detectors:** `detect_face`, then lidar for the distance
- **Logic:** rotate until a face is centred, drive until the lidar reads 0.4 m ahead, then `put_down()`, or hold
  the claw out and open it when `detect_hand` sees an open palm near it.
- **A goal behaviour** (`automated_search`, or a new one) chains them: `pick_up_colour` → `place_near_person`, which also makes it a voice
  command.
- *Written, and passing `tests/test_place_near_person.py` with a pretend robot and person. Still to do: the test on
  the real robot.* The new goal behaviour is `deliver_colour` (`automated_search` is left for students). Numbers are
  Hiwonder's: camera tilt +27 degrees to find faces, turning at 0.45 rad/s, driving at 0.1 m/s, backing off 5 cm.
  The face goes out of the top of the picture closer than about 1.2 m, so the last part is driven on the lidar
  alone. `release='palm'` waits `palm_wait` s for an open palm held close, then puts it down instead.

---

## Not ported
- **Voice and large-model programs** (`vocal_detect`, `tts_node`, `agent_process`, `llm_agent_progress`,
  `lm_app`): `voiceagentinterface` covers these.
- **`joystick_control`**: if wanted, it becomes a gamepad input interface that feeds `hold_action`, not a routine.
- **`app/hand_gesture`** (moving the robot by drawing shapes with a fingertip): low value. Do it last, if at all.

## Every new routine or behaviour also needs
1. The right name, so it is found (see 0.4): a routine's function has the same name as its file; a behaviour's class
   sets `name`. Nothing else needs registering.
2. A docstring with its settings, written the way the existing routines' docstrings are.
3. For a routine, clean-up in `finally`: stop the wheels, put the detectors back, `stop_routine()`. On a crash,
   `emergency_shutdown`, as in `face_tracking`.
4. A test on the robot with `avoid_obstacles` switched on, once that exists.

## Order and rough size
| Step | Items | Size |
|---|---|---|
| Phase 0 | Stop fix, behaviour manager, pause and resume, folder scanning, Robot Tester card, helpers, direction checks | 2-3 sessions |
| Phase 1 | `avoid_obstacles`, `follow_line_sensors`, `wander`, `follow_nearest`, `guard` | 1-2 sessions |
| Phase 2 | `follow_colour`, `follow_line_camera`, `pose_control`, `fall_alert` | 1-2 sessions |
| Phase 3 | `hand_control`, `mirror_expression`, `stop_on_palm` | 1 session, plus tuning with a person |
| Phase 4 | `pick_up_colour`, `place_near_person` and the goal behaviour | 1-2 sessions, mostly calibrating the grab |
