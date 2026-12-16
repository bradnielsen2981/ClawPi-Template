# Plan: the rest of the configurable settings

Follows on from CONFIG_PLAN.md (the Configure Robot page and the `config` table, already built). An audit on
2026-12-11 checked every file in `interfaces/` (including the detectors, behaviours, routines and their `__init__.py`
files), plus `app.py` and `robot.py`. It found two problems with what is built and a list of hard-coded values
that people will want to tune. This plan covers both. **Not started.**

Rules every new setting follows (as in CONFIG_PLAN.md):
- One row in `DEFAULTS` in `interfaces/configinterface.py`, with a key `<owner>.<name>`, type, datatype,
  default (the value the code uses today), min/max/step, label and description.
- Applied in `Robot.apply_config` (`interfaces/robotinterface.py`) at startup and on every change, or read with
  `self.CONFIG.get(...)` at the moment it is used. Nothing reads the table on every frame.
- Defaults equal today's values, so nothing changes until someone moves a slider.

---

## Phase 0: fix what is already there

### 0.1 Show every setting on the page (the Quietest command bug)
`voice.min_command_level` is in the table and applied to the robot, but no control on the page sets it. The
settings cards only show `detector` and `general` rows, and the Voice Agent card only has controls for the voice
and the volume.

- Show settings **by key prefix**, not only by type. The page gets a list of
  `(prefix, card, title, icon)` groups. A setting whose key starts with a prefix is drawn in that group by the
  existing `setting_control` macro.
- Keys that already have their own control are listed in `CUSTOM_CONTROLS` (in app.py, passed to the template)
  and skipped: `camera.*` (Picture and Frame Rate card), `voice.volume` and `voice.piper_voice` (Voice and volume).
- Add a **Listening** group (`<details>`, same style as Brain and Voice and volume) to the Voice Agent card, for
  `voice.*` settings. `voice.min_command_level` is the first one in it.
- Move the detector-group macro out of `config.html` into `templates/parts/settings_group.html` so every card can
  use it.

**Done when:** a `SELECT key FROM config` lists nothing that is missing from the page, other than the keys in
`CUSTOM_CONTROLS`. A check in `Config` (logged at startup) warns about any key with no group.

### 0.2 Reload a model when a load-time setting changes
`CameraInterface.apply_detector_settings` reloads a model only when `confidence_level` changes. Make the list of
reload settings part of each detector: a class attribute `reload_settings`, for example
`('confidence_level', 'num_hands')` on HandDetector. Reload when any of them changes and the model is loaded.

| Detector | reload_settings |
|---|---|
| detect_face | confidence_level, full_range |
| detect_hand | confidence_level, num_hands |
| detect_pose | confidence_level, num_poses |
| detect_expression | confidence_level, num_faces |
| detect_object | size (calls `load(self.model_name, size)`); confidence_level is read every frame |

**Done when:** changing Hand → "Most hands" while hand detection runs takes effect within about a second,
without turning detection off and on. It is logged in camera.log.

---

## Phase 1: detectors (Detector Settings card)

| key | datatype | range (step) | default | notes |
|---|---|---|---|---|
| `detection.sticky` | bool | – | true | `CAMERA.sticky_detections` (keep detections for N s) |
| `detection.output_text` | bool | – | true | frame rate written on the video |
| `detection.output_detection_text` | bool | – | false | each detector's summary on the video |
| `detection.min_frame_turn` | int | 1–6 | 2 | detectors take turns: each runs every N frames |
| `detect_colour.one_colour_per_frame` | bool | – | true | check one colour per frame, in turn |
| `detect_colour.process_width` | choice | 160, 320, 640 | 320 | sets `process_size` to (w, w*3/4) (needs a small setter, since it is a tuple) |
| `detect_line.colour` | choice | the colours in the LAB file | black | line to follow. The choices are only known once the camera is loaded, so add a datatype `choice` whose list is filled in by the camera at startup (`Config.set_choices(key, list)`) |
| `detect_object.overlap_threshold` | float | 0.1–0.9 (0.05) | 0.45 | boxes overlapping more are merged |
| `detect_object.size` | choice | 320, 640 | 320 | 640 sees further but is about 4x slower (reload, see 0.2) |
| `detect_face.full_range` | bool | – | false | faces up to about 5 m instead of 2 m (reload) |
| `detect_hand.num_hands` | int | 1–4 | 2 | reload |
| `detect_pose.num_poses` | int | 1–4 | 1 | reload |
| `detect_expression.num_faces` | int | 1–4 | 1 | reload |

`apply_detector_settings` needs one change: `detection.*` keys go to the camera, not to a detector (today only
`detection.expire_time` is handled, as a special case. Make it a small map from key to camera attribute).

Left out on purpose: `detect_line.rois` (a list of strips, best set in code), and `find_line`/`find_crossing`
(set by the Detect menu).

**Done when:** each new slider or switch visibly changes detection while the detector runs.

---

## Phase 2: voice agent (Listening group in the Voice Agent card)

| key | datatype | range (step) | default | where it goes |
|---|---|---|---|---|
| `voice.min_command_level` | int | 0–5000 (100) | 1500 | already in the table (0.1 puts it on the page) |
| `voice.loud_threshold` | int | 1000–30000 (500) | 8000 | `SOUND.loud_threshold` (claps, bangs) |
| `voice.silence_seconds` | float | 0.3–3 (0.1) | 1.0 | `SOUND.silence_seconds`: quiet that ends a sentence |
| `voice.max_record_seconds` | float | 2–20 (1) | 8 | `SOUND.max_record_seconds` |
| `voice.start_timeout` | float | 1–15 (0.5) | 5 | `SOUND.start_timeout`: time to start talking after the wake word |
| `voice.llm_timeout` | float | 2–30 (1) | 8 | replace the module constant `LLM_TIMEOUT` with `self.llm_timeout` |
| `voice.wake_phrase` | text | – | I'm here. | `WAKE_PHRASE` → `self.wake_phrase` |
| `voice.no_voice_phrase` | text | – | Sorry, I didn't hear anything. | `NO_VOICE_PHRASE` → `self.no_voice_phrase` |
| `voice.stop_words` | text | – | stop, halt, freeze | comma separated. `STOP_WORDS` → `self.stop_words`. The Vosk stop recogniser must be rebuilt when it changes (set `_stop_recogniser = None`) |
| `voice.default_colours` | text | – | red, green, blue | "look for colours" with no colour named. Only names in the LAB file are kept |

Also: the voice agent's own `DRIVE_SPEED` / `DRIVE_TURN_SPEED` are copies of the robot's. Replace them with
`self.robot.DRIVE_SPEED` / `TURN_SPEED`, so Phase 3 covers both.

Watch out: the wake and no-voice phrases are turned into sound files once, ahead of time (`_prompt_wav`, around
line 1517). A change must clear that cache entry, or the old phrase is still played.

**Done when:** each value can be changed while listening, and the next sentence uses it.

---

## Phase 3: robot movement (new Movement card, config page)

Today these are module constants in `robotinterface.py`, and `HOLD_DRIVES` is built from them **when the file is
imported**, so changing them later does nothing. First restructure:
- `HOLD_DRIVES` becomes a method `_hold_drive(action)` that works out (forward, left, turn) from the current
  `self.DRIVE_SPEED`, `self.TURN_SPEED` and `self.orbit_radius` each time.
- `HOLD_TIMEOUT`, `CAMERA_SPEED` and `CLAW_SPEED` become instance attributes set in `__init__` (same defaults),
  used by `hold_action` and `_hold_loop`.

| key | datatype | range (step) | default | notes |
|---|---|---|---|---|
| `movement.drive_speed` | float | 0.05–0.4 (0.01) | 0.15 m/s | `self.DRIVE_SPEED`: buttons, routines and voice |
| `movement.turn_speed` | float | 0.1–3.0 (0.1) | 0.5 rad/s | `self.TURN_SPEED` |
| `movement.orbit_radius` | float | 0.1–1.0 (0.05) | 0.3 m | Orbit buttons |
| `movement.camera_speed` | int | 10–180 (10) | 60 °/s | held tilt/pan buttons |
| `movement.claw_speed` | int | 100–1500 (50) | 500 µs/s | held claw buttons |
| `movement.hold_timeout` | float | 0.5–5 (0.1) | 1.5 s | stops a held move if the browser goes quiet. Keep it short: this is a safety stop |

The max limits stay under the hard limits in `clawpiinterface.py` (`MAX_LINEAR_SPEED` 0.4, `MAX_ANGULAR_SPEED`
3.0), which stay constants.

**Done when:** the Dashboard's movement buttons and a routine both use a changed drive speed without a restart.

---

## Phase 4: hardware calibration (new Calibration card, config page, collapsed by default)

These are servo positions. A wrong value can push a servo against its end stop, so:
- every range is inside `SERVO_LIMITS` for that servo (pulse widths in µs);
- each row gets a **Try** button that moves the servo to the value (slowly, `duration=1.0`), so the effect is seen
  before it is relied on;
- the card has a warning line and its own **Defaults** button.

First restructure: the module constants in `clawpiinterface.py` become instance attributes of `ClawPi` (same
names in lower case, same defaults), used by `open_claw`, `close_claw`, `raise_claw`, `lower_claw`,
`set_claw`/`set_lift`, `point_camera`/`_camera_pulse` and the home position. `robotinterface.py`'s `PAN_RANGE`,
`TILT_RANGE` and `CAMERA_LIMIT` (built at import) become a method that works them out from the current values.
`mappinginterface.py` reads the trims from the robot instead of importing them.

| key | datatype | range (step) | default | notes |
|---|---|---|---|---|
| `servo.camera_pan_trim` | float | -20–20 (0.5) | 0 ° | straight ahead correction |
| `servo.camera_tilt_trim` | float | -20–20 (0.5) | 0 ° | |
| `servo.camera_tilt_home` | int | 1000–2400 (10) | 1200 µs | start position |
| `servo.camera_pan_home` | int | 500–2500 (10) | 1500 µs | |
| `servo.camera_angle_limit` | int | 20–60 (5) | 60 ° | furthest pan/tilt |
| `servo.camera_tilt_down_limit` | int | -60–0 (1) | -33 ° | furthest down |
| `servo.claw_closed` | int | 1500–2500 (10) | 1530 µs | must stay below claw_open |
| `servo.claw_open` | int | 1500–2500 (10) | 2200 µs | |
| `servo.claw_lift_down` | int | 1200–2200 (10) | 1200 µs | must stay below claw_lift_up |
| `servo.claw_lift_up` | int | 1200–2200 (10) | 1800 µs | |

Pairs that must stay in order (closed < open, down < up) are checked in `Robot.apply_config`. A change that breaks
the order is refused, with a message on the card. This needs `Config.set` to accept a `validate` hook, or a
check in `/set_config` before saving.

**Done when:** after setting the claw positions with Try, the Dashboard's claw buttons stop exactly at them, and
the camera's Centre button points straight ahead after a trim change.

---

## Phase 5: sensors and mapping (new Sensors and Mapping card, config page)

| key | datatype | range (step) | default | where it goes |
|---|---|---|---|---|
| `line_follower.mode` | choice | dark_line, light_line | dark_line | `LINE_FOLLOWER.set_mode()` |
| `lidar.scan_expire_time` | float | 0.2–5 (0.1) | 1.0 s | `LIDAR.scan_expire_time`. The lidar is made on first use, so apply when it is created too |
| `mapping.merge_distance` | float | 0.1–2 (0.1) | 0.5 m | same object if closer than this |
| `mapping.min_sightings` | int | 1–10 | 2 | sightings before an object counts |
| `mapping.max_object_distance` | float | 0.5–6 (0.5) | 3.0 m | ignore detections further away |
| `mapping.tagging_rate` | float | 0.05–2 (0.05) | 0.2 s | time between looks at the detections |
| `mapping.lidar_match_angle` | float | 0.5–10 (0.5) | 3.0 ° | lidar hits counted as the object |
| `mapping.map_fps` | int | 1–10 | 2 | `MAP_FPS` in app.py (map pictures a second) |

`LIDAR` and `MAPPING` are only created the first time they are used (the properties in `robotinterface.py`).
`apply_config` should only set them if they exist, and the properties should apply the saved settings when they
create them.

---

## Phase 6: routines and the app (new Routines card, plus General)

| key | datatype | range (step) | default | where it goes |
|---|---|---|---|---|
| `face_tracking.gain` | float | 0.01–0.2 (0.01) | 0.05 | `TRACKING_GAIN`: how hard it turns toward the face |
| `face_tracking.max_step` | int | 1–20 | 8 ° | biggest single move |
| `face_tracking.dead_zone` | int | 0–100 (5) | 25 px | counts as centred |
| `face_tracking.move_time` | float | 0.05–0.5 (0.05) | 0.15 s | |
| `face_tracking.settle_time` | float | 0–0.5 (0.05) | 0.15 s | |
| `face_tracking.timelimit` | int | 10–1800 (10) | 300 s | `FACE_TRACKING_TIMELIMIT` in app.py |
| `routines.pause_time` | float | 0.1–5 (0.1) | 1.0 s | `PAUSETIME` in routine_tools.py |
| `general.log_level` | choice | DEBUG, INFO, WARNING | INFO | applied at the next app start: app.py reads it after `CONFIG` is made and calls `setup_logging` again |

The routines read these with `self.CONFIG.get(...)` when they start, so a change applies to the next run. Keep the
module constants as the fallback for when `self.CONFIG` is None (robot.py run on its own).

---

## Not included (stay as constants)
- hardware wiring and addresses: ROS topic names, device paths, servo IDs, I2C and serial settings, the
  microphone's sample rate, the WonderEcho packet codes
- model and file paths, label lists, gesture and keypoint tables
- `MAX_LINEAR_SPEED` / `MAX_ANGULAR_SPEED` (the hard safety limits the settings above stay under)
- password hashing, log file names and formats
- language model provider web addresses and model names (the Brain form already covers the choices)
- each routine's and behaviour's own arguments (time limits, colours, distances), which are passed in each time
- the SLAM launch files, the robot and lidar positions on the chassis (measured once, not tuned)

---

## Page layout
The config page grows from 3 to 7 settings areas. To keep it usable:
- Left column: Camera, Detection buttons, Picture and Frame Rate, Voice Agent (with the new Listening group),
  **Movement**, **Calibration** (collapsed).
- Right column: Detection Data, Detector Settings, **Sensors and Mapping**, **Routines**, General Settings.
- Each new card has a **Defaults** button (`/reset_config` with its prefix: needs `reset(prefix=...)` in `Config`,
  since today it resets by type).

## Order of work
1. Phase 0 (the bug and the reload list), since later phases build on both.
2. Phase 1 and Phase 2: no restructuring, low risk.
3. Phase 5 and Phase 6: small changes, mostly reading `self.CONFIG`.
4. Phase 3: restructure the hold tables, then add the settings. Test every movement button.
5. Phase 4 last: the most restructuring, and it moves hardware. Test each Try button with the robot on a stand.

**Done when (whole plan):** every setting in the tables above changes the robot without a restart (except the
log level), keeps its value after Shutdown → Load Robot and an app restart, and resets with its card's
Defaults button.

## Open questions
- **Calibration access:** admin only (like the rest of the page), or behind an extra confirm, given that it moves
  servos?
- **Voice phrases and stop words as free text:** fine for one admin. If students get access later, limit the length
  and characters.
- **Log level:** change it on the page (applied at the next restart), or leave it in app.py where it is now?
