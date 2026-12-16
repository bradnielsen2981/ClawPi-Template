# Plan: Configure Robot page and the `config` table

A second page, **Configure Robot** (`/config`), for setting the robot up. The Dashboard keeps what is needed to
drive the robot. The camera's picture settings and the Voice Agent card move to the new page, and tuning values
are saved in a new `config` table in `databases/test.db`.

**Status (2026-12-11): built.** The open questions at the end were all answered "yes": the Dashboard keeps a voice
badge, the config page has no SLAM map or Sensors, camera tilt/pan stays, and `/config` is admin only.
Differences from the plan:
- The language model choices (provider, model, speech to text, voice engine, stop word) stay in
  `secrets/llm_settings.json` with the API keys. They are stored per provider next to the keys, and the Brain form
  already saves them, so moving them would split one setting across two places.
- Detector keys use the detector's attribute name (`detect_face.confidence_level`, not `detect_face.confidence`),
  so `CameraInterface.apply_detector_settings` can set them without a lookup table.
- The JavaScript is split into `robot_common.js`, `dashboard.js`, `voice_card.js`, `camera_settings.js` and
  `config.js`. Each card registers itself with `on_robot_shown`, `on_robot_hidden` and `add_poller`, and the last
  script calls `start_page()`. The shared HTML is in `templates/parts/`.

---

## 1. Database: the `config` table

### 1.1 Schema
The columns you asked for (`key`, `type`, `min`, `max`, `value`), plus a few more that the page and the code need:

```sql
CREATE TABLE config (
   key         TEXT PRIMARY KEY NOT NULL,          -- e.g. 'camera.gamma', 'detect_face.confidence'
   type        TEXT NOT NULL CHECK (type IN ('interface','detector','general')),
   datatype    TEXT NOT NULL DEFAULT 'float' CHECK (datatype IN ('int','float','bool','text','choice')),
   value       TEXT NULL,                           -- stored as text, converted using datatype
   default_value TEXT NULL,                         -- for the "Reset" button
   min         REAL NULL,                           -- NULL = no limit (and for bool/text)
   max         REAL NULL,
   step        REAL NULL,                           -- slider step
   choices     TEXT NULL,                           -- for datatype 'choice': JSON list, e.g. '["piper","openai"]'
   label       TEXT NOT NULL,                       -- shown on the page: 'Gamma (brightens shadows)'
   description TEXT NULL,                           -- tooltip/help text
   updated     DATE DEFAULT (datetime('now','localtime'))
);
```

Why the extra columns:
- **`datatype`**: SQLite stores `value` as text. Without this column the code can't tell whether `'1'` means
  True, 1 or 1.0.
- **`default_value`**: lets the page offer **Reset to default** and lets the code rebuild a missing row.
- **`step`, `label`, `description`**: with these the page can build every slider from the table, so adding a
  setting needs no HTML.
- **`choices`**: for dropdowns such as the speech engine or the YOLO model.
- **Dotted keys** (`<owner>.<name>`) group settings per detector or interface without another column.
  `type` still decides which card a setting appears on.

Not stored in the table: **API keys** stay in `secrets/llm_settings.json`, which git ignores. The database file is
in git and is easy to copy, so secrets don't belong in it.

### 1.2 Starting values (seeded, never overwritten)
`interfaces/configinterface.py` holds a `DEFAULTS` list, one entry per setting. At startup each entry is written
with `INSERT OR IGNORE`. New settings appear automatically, and values that were already changed are kept. Add
the `CREATE TABLE` to `databases/createscript.txt` as well.

First settings to move into the table (they are all hard-coded today):

| key | type | datatype | min–max | default | now in |
|---|---|---|---|---|---|
| `camera.auto_exposure` | interface | bool | – | true | `CAMERA_DEFAULTS` + `~/.config/clawpi/camera_settings.json` |
| `camera.exposure_ms` | interface | int | 5–160, step 5 | 20 | same |
| `camera.gamma` | interface | int | 1–500 | 67 | same |
| `camera.brightness` | interface | int | -128–127 | 0 | same |
| `voice.min_command_level` | interface | int | 0–5000, step 100 | 1500 | `MIN_COMMAND_LEVEL` |
| `voice.volume` | interface | int | 0–100, step 5 | 50 | ALSA mixer |
| `voice.piper_voice` | interface | choice | – | en_US-ryan-medium | `~/.config/clawpi/piper_voice` |
| `detect_colour.min_area` | detector | int | 100–5000 | 800 | `ColourDetector.min_area` |
| `detect_face.confidence` | detector | float | 0.1–0.95, step 0.05 | 0.5 | `FaceDetector.confidence_level` |
| `detect_hand.confidence` / `detect_hand.gesture_confidence` | detector | float | 0.1–0.95 | 0.5 / 0.6 | `HandDetector` |
| `detect_pose.confidence` | detector | float | 0.1–0.95 | 0.5 | `PoseDetector` |
| `detect_expression.confidence` + one per `THRESHOLDS` entry | detector | float | 0–1 | as now | `detect_expression.py` |
| `general.robot_name` | general | text | – | Wally | `ROBOT_NAME` |
| `general.login_timeout` | general | int | 15–600 | 60 | `LOGIN_TIMEOUT` in app.py |

Start with the camera and detector rows. Move the voice rows in step 4, after the card has moved.

### 1.3 `interfaces/configinterface.py`
A small `Config` class that uses the existing `Database`:
- `seed()`: creates the table if it is missing and inserts any missing defaults.
- `get(key)`: returns the value converted to its datatype. Values come from an **in-memory cache** filled at
  startup, so detectors that check settings every frame never touch the SD card.
- `set(key, value)`: converts and validates the value (clamps to min/max, checks `choices`), writes it to the
  database, updates the cache, then calls any listeners registered for that key. Returns the stored value, or
  raises `ValueError`.
- `all(type=None)`: returns every row as a dict, for the page.
- `reset(key)`: sets the value back to `default_value`.
- `on_change(prefix, callback)`: lets the camera and detectors apply a change straight away, e.g.
  `CONFIG.on_change('camera.', camera.apply_config)`.

Create it once in app.py next to `DATABASE` (`CONFIG = Config(DATABASE)`) and pass it to `Robot(DATABASE, CONFIG)`.
The robot hands it to the camera and voice interfaces, and the camera hands it to each detector.

**Done when:** deleting `test.db`'s config table and restarting recreates it with the defaults, and a value
changed with `CONFIG.set` survives a restart.

---

## 2. Routes (app.py)

- **`GET /config`**: renders `config.html`, with `robot_loaded` and `CONFIG.all()` grouped by `type`. Same login
  check as `/dashboard`.
- **`GET /config_values?type=detector`**: JSON list of the rows (for refreshing the page).
- **`POST /set_config`** (`key`, `value`) → `CONFIG.set`. Replies `{message, key, value}` with the stored
  (clamped) value, so the slider can snap to it. Only keys already in the table are accepted.
- **`POST /reset_config`** (`key`, or `type` to reset a whole card).
- `/set_camera_settings`, `/set_volume`, `/set_piper_voice` and `/set_llm_settings` keep working, but save
  through `CONFIG` instead of their JSON files. The Fast and Defaults buttons write all four camera keys at once.
- Settings change in the database even when the robot is not loaded. They take effect the next time it loads.

---

## 3. Pages

### 3.1 Dashboard (`templates/dashboard.html`)
- Header: add a **Configure Robot** button (`<a href="/config" class="btn btn-outline-info">`, icon
  `fa-sliders`) next to **Shutdown Robot**. Show it whether or not the robot is loaded, because settings can be
  changed before loading.
- Camera card: remove the `<details id="picture_settings">` block. A small link to the config page can sit next
  to the fps badge instead.
- Remove the **Voice Agent** card (`#voice_card`).
- Everything else stays: camera, camera/detection buttons, Detection Data, Movement, SLAM map, Sensors.

### 3.2 Configure Robot (`templates/config.html`, new)
A copy of the Dashboard layout (same header, loader, Load Robot and shutdown alerts), with **Back to Dashboard** in
place of Configure Robot:

**Left column (2/3)**
1. **Camera**: the live feed and fps badge, so you can see the effect of each change.
2. **Camera and detection buttons**: tilt/pan and the Detect menus, so detectors can be turned on while tuning.
3. **Picture and frame rate** card (new): the contents of the old `<details>`, as an open card with the Fast and
   Defaults buttons, the auto exposure switch and the three sliders.
4. **Voice Agent** card: moved here unchanged (status, mic level, transcript, typed commands, Brain, Voice and
   volume).

**Right column (1/3)**, in place of Movement:
5. **Detection Data**: the live readout (same `#detection_data` / `#detection_raw` as the dashboard), so it sits
   beside the sliders that affect it.
6. **Detector settings** (suggested): sliders built from the `detector` rows, grouped by detector (Colour, Face,
   Hand, Pose, Expression). Only the group for the detectors that are on is expanded. Each row has a value label
   and a reset icon.
7. **General settings** (suggested): rows of type `general`.

Left out: the Movement card, the SLAM map and Sensors (see open questions).

Optional: add Dashboard and Configure links to the navbar in `layout.html` (it already marks the current page
`active`).

### 3.3 JavaScript
`static/js/dashboard.js` (945 lines) runs everything on one page. Split it so both pages can share code:
- `static/js/robot_common.js`: load/shutdown, heartbeat, `post()`, hold buttons (used for tilt/pan),
  detection menus, detection data polling.
- `static/js/voice_card.js`: everything from "The button turns listening on and off" to the end of the
  volume code.
- `static/js/camera_settings.js`: `show_camera_settings` … `send_camera_settings`.
- `static/js/dashboard.js`: movement, map, sensors, face tracking button.
- `static/js/config.js` (new): builds the setting sliders from `/config_values` and sends a change to
  `/set_config` after a 300 ms pause in dragging (debounced), not on every step.

Both pages load `robot_common.js` and their own scripts, in this order. Each poller starts only if its elements
are on the page (e.g. `if (document.getElementById('voice_card'))`), so a missing card never throws.

---

## 4. Order of work
1. `configinterface.py`, the table, seeding, and the `CONFIG` object in app.py. Nothing visible changes yet.
2. `/config` route and `config.html` copied from the dashboard: header buttons, Movement swapped for Detection Data.
3. Split the JavaScript and check that the Dashboard still works exactly as before.
4. Move the Picture and frame rate block into its own card on the config page. Camera settings save to the
   `config` table, and the values in `camera_settings.json` are imported once.
5. Move the Voice Agent card. Volume, Piper voice and the non-secret LLM choices save to the `config` table.
6. Detectors read their settings from `CONFIG` on load and listen for changes. Add the Detector settings card.
7. General settings card, and remove the old JSON setting files once nothing reads them.

**Done when:** every slider on the config page changes the robot live, the value is still there after
Shutdown → Load Robot and after restarting the app, and the Dashboard no longer shows the picture settings or the
voice card.

---

## Open questions
- **Voice on the Dashboard:** with the card moved, nothing on the Dashboard shows what the robot heard or lets
  you type a command. Suggestion: keep a small "Voice: listening/off" badge with a link to the config page in the
  dashboard header.
- **SLAM map and Sensors on the config page:** left out to keep the page focused and lighten the Pi's load (one
  less stream). Keep them if you want the page to be a full copy.
- **Camera tilt/pan on the config page:** kept, since aiming the camera helps when tuning detection. Remove it
  too if "no movement" should also cover the camera.
- **Who can change settings:** users have a `permission` column. Should `/config` be admin-only?
