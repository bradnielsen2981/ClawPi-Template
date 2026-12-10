/* This is your dashboard JavaScript, it has been embedded into dashboard.html */

//---LOAD AND SHUTDOWN THE ROBOT------------------------------------------------------
// The camera, cards and controls (#dashboard) only show once the robot has finished loading
function hide_dashboard()
{
    dashboard.style.display = "none";
    board_offline_alert.style.setProperty('display', 'none', 'important');
    videofeed.innerHTML = ' ';
    mapfeed.innerHTML = ' ';
    show_map_status('off');
    show_voice_status(false, 'off');
    stop_mic_monitor();
    end_hold();
    load_robot_button.style.display = "inline-flex";
    robot_buttons.style.display = "none";
    shutdown_robot_button.style.display = "none";
    camera_fps.textContent = "offline";
    stop_polling();
}
function show_dashboard()
{
    loader.style.display = 'none';
    dashboard.style.display = "";
    // A new address each time: with the same address the browser reuses the picture it already has
    // (the last frame before shutdown) instead of opening a new video stream
    videofeed.innerHTML = '<img src="/videofeed?t=' + Date.now() + '" class="videofeed" alt="Robot camera">';
    mapfeed.innerHTML = '<img src="/mapfeed?t=' + Date.now() + '" class="videofeed" alt="Live SLAM map">';
    robot_buttons.style.display = "flex";
    shutdown_robot_button.style.display = "inline-flex";
    load_robot_button.style.display = "none";
    start_polling();
    load_voice_settings();
    load_camera_settings();
    load_llm_settings();
}

load_robot_button.onclick = load_robot;
function load_robot()
{
    if (robot_loaded == 0)
    {
        shutdown_alert.style.setProperty('display', 'none', 'important');
        load_robot_button.style.display = 'none';
        loader.style.display = 'block';
        new_ajax_helper('/load_robot', load_robot_handler);
    }
}
function load_robot_handler(response)
{
    if (response.message == 'robot loaded') {
        robot_loaded = 1;
        show_dashboard();
    } else { // load failed or no longer logged in
        loader.style.display = 'none';
        load_robot_button.style.display = "inline-flex";
        check_logged_in(response);
    }
}

shutdown_robot_button.onclick = shutdown_robot;
function shutdown_robot()
{
    if (robot_loaded == 1)
    {
        hide_dashboard();
        set_all_detection_buttons_off();
        new_ajax_helper('/shutdown_robot', shutdown_robot_handler);
    }
}
function shutdown_robot_handler(response)
{
    load_robot_button.style.display = "inline-flex"; robot_loaded = 0;
}

//---ONE USER AT A TIME--------------------------------------------------------------
// The server logs this browser out if it goes quiet, so keep telling it we're still here
function check_logged_in(response)
{
    if (response && response.message == 'not logged in') { window.location = '/'; }
}
async function heartbeat()
{
    try {
        var response = await fetch('/heartbeat', { method: 'POST' });
        if (response.status == 401) { window.location = '/'; }
    } catch (error) { }
}
setInterval(heartbeat, 15000);

//---FACE TRACKING--------------------------------------------------------------------
// One button: starts the face_tracking routine, or stops it while it runs. Its look follows the robot's
// routine (from /sensor_data), so it is right even when tracking was started by voice or ended by itself.
var face_tracking_on = false;
function show_face_tracking(on)
{
    face_tracking_on = on;
    face_tracking_button.className = 'btn ' + (on ? 'btn-primary' : 'btn-outline-primary');
    face_tracking_button.innerHTML = '<i class="fa-solid ' + (on ? 'fa-stop' : 'fa-face-smile') +
                                     '" aria-hidden="true"></i> ' + (on ? 'Stop tracking' : 'Track face');
    face_tracking_button.setAttribute('aria-label', on ? 'Stop face tracking' : 'Start face tracking');
}
face_tracking_button.onclick = async function () {
    end_hold();
    if (face_tracking_on) { show_face_tracking(false); await post('/stop', {}); }
    else {
        // Tracking turns face detection on, so light up its button straight away (the poll keeps it in step)
        show_face_tracking(true);
        if (detect_groups.people) { show_people_model(detect_groups.people, 'face'); set_button_state(detect_groups.people, true); }
        await post('/start_face_tracking', {});
    }
};

//---SENDING TO THE SERVER------------------------------------------------------------
// Posts form fields to a Flask route and returns its JSON reply (or {message: ...} if it failed)
async function post(url, fields)
{
    var form = new FormData();
    for (var key in fields) { form.append(key, fields[key]); }
    try {
        var response = await fetch(url, { method: 'POST', body: form });
        var reply = await response.json();
        check_logged_in(reply);
        return reply;
    } catch (error) {
        return { message: 'request failed: ' + error };
    }
}

//---CAMERA TILT AND PAN--------------------------------------------------------------
// Tilt and pan are hold-down buttons (below). Centre is a normal click.
function show_camera_angles(reply)
{
    if (reply && reply.pan !== undefined) {
        camera_angles.textContent = 'pan ' + reply.pan + '°  tilt ' + reply.tilt + '°';
    }
}
camera_centre_button.onclick = async function () {
    end_hold();
    show_camera_angles(await post('/camera_centre', {}));
};

//---HOLD-DOWN BUTTONS (movement, claw, camera)---------------------------------------
// While a .hold-btn is held its action is sent every HOLD_RESEND_MS. Letting go sends /release (stop).
// If the robot hears nothing for 1.5 seconds it stops by itself, so a lost release can't leave it running.
var HOLD_RESEND_MS = 500;
var held = null;              // {button, timer} of the button being held
var hold_seq = Date.now();    // numbers every hold/release so the robot ignores one that arrives late

async function send_hold(url, fields)
{
    fields.seq = ++hold_seq;
    var reply = await post(url, fields);
    show_camera_angles(reply);
    return reply;
}

function start_hold(button)
{
    if (robot_loaded != 1 || (held && held.button === button)) { return; }
    if (held) { clearInterval(held.timer); held.button.classList.remove('holding'); }
    var action = button.dataset.action;
    button.classList.add('holding');
    held = { button: button, timer: setInterval(function () { send_hold('/hold', { action: action }); }, HOLD_RESEND_MS) };
    send_hold('/hold', { action: action });
}

function end_hold()
{
    if (!held) { return; }
    clearInterval(held.timer);
    held.button.classList.remove('holding');
    held = null;
    send_hold('/release', {});
}

document.querySelectorAll('.hold-btn').forEach(function (button) {
    // Mouse, touch and pen. Capturing the pointer means the release is seen even off the button.
    button.addEventListener('pointerdown', function (event) {
        if (event.button !== 0) { return; }
        event.preventDefault();
        button.setPointerCapture(event.pointerId);
        start_hold(button);
    });
    ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(function (name) {
        button.addEventListener(name, function () { if (held && held.button === button) { end_hold(); } });
    });
    button.addEventListener('contextmenu', function (event) { event.preventDefault(); }); // long press on a phone
    // Keyboard: hold Space or Enter on a focused button
    button.addEventListener('keydown', function (event) {
        if (event.key === ' ' || event.key === 'Enter') { event.preventDefault(); if (!event.repeat) { start_hold(button); } }
    });
    button.addEventListener('keyup', function (event) {
        if ((event.key === ' ' || event.key === 'Enter') && held && held.button === button) { end_hold(); }
    });
});

// Arrow keys pan and tilt the camera for as long as they are held
var ARROW_KEYS = { ArrowUp: 'camera_up', ArrowDown: 'camera_down', ArrowLeft: 'camera_left', ArrowRight: 'camera_right' };
function typing_in(target) { return target.closest('input, select, textarea, [contenteditable]'); }
document.addEventListener('keydown', function (event) {
    var action = ARROW_KEYS[event.key];
    if (!action || robot_loaded != 1 || typing_in(event.target)) { return; }
    event.preventDefault(); // don't scroll the page
    if (!event.repeat) { start_hold(document.querySelector('.hold-btn[data-action="' + action + '"]')); }
});
document.addEventListener('keyup', function (event) {
    var action = ARROW_KEYS[event.key];
    if (action && held && held.button.dataset.action === action) { end_hold(); }
});

// Stop if the window loses focus or the tab is hidden while something is held
window.addEventListener('blur', end_hold);
document.addEventListener('visibilitychange', function () { if (document.hidden) { end_hold(); } });

move_stop_button.onclick = function () { end_hold(); post('/stop', {}); };

//---DETECTION BUTTONS----------------------------------------------------------------
// Each detection is a .detect-group: a toggle button plus a dropdown of options (checkboxes or radios).
var detect_groups = {};    // detector -> group element
var DETECTOR_NAMES = { colour: ['detect_colour'], line: ['detect_line'], object: ['detect_object'],
                       people: ['detect_pose', 'detect_hand', 'detect_expression', 'detect_face'] };
// Detect People runs one of these at a time: radio value -> detector name
var PEOPLE_MODELS = { pose: 'detect_pose', hand: 'detect_hand', expression: 'detect_expression', face: 'detect_face' };

// People: the chosen model first, then the gestures ticked for it. Others: every ticked option.
function chosen_options(group)
{
    if (group.dataset.detector === 'people') {
        var model = people_model(group);
        var panel = group.querySelector('.people-options[data-model="' + model + '"]');
        var gestures = panel ? Array.from(panel.querySelectorAll('input.gesture:checked')).map(function (i) { return i.value; }) : [];
        return [model].concat(gestures);
    }
    return Array.from(group.querySelectorAll('.dropdown-menu input:checked'))
                .filter(function (input) { return input.value; })
                .map(function (input) { return input.value; });
}

function people_model(group)
{
    var radio = group.querySelector('input.people-model:checked');
    return radio ? radio.value : 'pose';
}

// Selects a people model and shows only its gestures
function show_people_model(group, model)
{
    group.querySelectorAll('input.people-model').forEach(function (radio) { radio.checked = radio.value === model; });
    group.querySelectorAll('.people-options').forEach(function (panel) { panel.hidden = panel.dataset.model !== model; });
}

// Whether the group's detection is running, given the robot's active detectors. For people, the menu also
// follows whichever model is really on (e.g. face tracking turns face detection on).
function sync_group(group, detectors)
{
    var running = DETECTOR_NAMES[group.dataset.detector].filter(function (name) { return detectors.includes(name); });
    if (group.dataset.detector === 'people' && running.length && !running.includes(PEOPLE_MODELS[people_model(group)])) {
        var model = Object.keys(PEOPLE_MODELS).find(function (m) { return PEOPLE_MODELS[m] === running[0]; });
        show_people_model(group, model);
    }
    set_button_state(group, running.length > 0);
}

function set_button_state(group, on)
{
    group.dataset.on = on ? '1' : '0';
    group.querySelectorAll('.btn').forEach(function (button) {
        button.classList.toggle('btn-success', on);
        button.classList.toggle('btn-outline-secondary', !on);
    });
}

function set_busy(group, busy)
{
    group.dataset.busy = busy ? '1' : '0';
    var toggle = group.querySelector('.detect-toggle');
    toggle.disabled = busy;
    var spinner = toggle.querySelector('.spinner-border');
    if (busy && !spinner) {
        toggle.insertAdjacentHTML('beforeend', '<span class="spinner-border spinner-border-sm" aria-hidden="true"></span>');
    } else if (!busy && spinner) {
        spinner.remove();
    }
}

// Sends the group's state to the server. Turning on with nothing chosen (colours, line) turns it off.
async function send_detection(group, on)
{
    if (robot_loaded != 1) { return; }
    var detector = group.dataset.detector;
    var options = chosen_options(group);
    set_busy(group, true);
    var reply = await post('/set_detection', { detector: detector, on: on ? '1' : '0', options: options.join(',') });
    set_busy(group, false);
    if (reply.detectors) {
        sync_group(group, reply.detectors);
    } else {
        console.log(reply.message);
    }
}

function set_all_detection_buttons_off()
{
    Object.values(detect_groups).forEach(function (group) { set_button_state(group, false); });
}

document.querySelectorAll('.detect-group').forEach(function (group) {
    detect_groups[group.dataset.detector] = group;
    set_button_state(group, false);

    // The main button turns the detection on or off
    group.querySelector('.detect-toggle').addEventListener('click', function () {
        var turning_on = group.dataset.on !== '1';
        // Turning people detection off also stops face tracking (the routine sees face detection go off and ends)
        if (!turning_on && group.dataset.detector === 'people' && face_tracking_on) { show_face_tracking(false); }
        send_detection(group, turning_on);
    });

    // Changing the options while it is on updates the robot straight away
    group.querySelectorAll('.dropdown-menu input').forEach(function (input) {
        input.addEventListener('change', function () {
            var panel = input.closest('.people-options');
            if (input.classList.contains('people-model')) {
                show_people_model(group, input.value);
                // Switching away from face while tracking ends the tracking (its face detection is turned off)
                if (input.value !== 'face' && face_tracking_on && group.dataset.on === '1') { show_face_tracking(false); }
            } else if (input.classList.contains('gesture-all')) {
                panel.querySelectorAll('input.gesture').forEach(function (box) { box.checked = input.checked; });
            } else if (panel) {
                var boxes = Array.from(panel.querySelectorAll('input.gesture'));
                panel.querySelector('.gesture-all').checked = boxes.every(function (box) { return box.checked; });
            }
            if (group.dataset.on === '1') { send_detection(group, true); }
        });
    });
});

stop_detection_button.onclick = function () {
    new_ajax_helper('/turn_off_detection', function () { set_all_detection_buttons_off(); });
};

//---DETECTION DATA CARD--------------------------------------------------------------
var poll_timer = null, sensor_timer = null, map_timer = null, voice_timer = null;
function start_polling()
{
    if (!poll_timer) { poll_detection_data(); poll_timer = setInterval(poll_detection_data, 500); }
    if (!sensor_timer) { poll_sensor_data(); sensor_timer = setInterval(poll_sensor_data, 1000); }
    if (!map_timer) { poll_map_status(); map_timer = setInterval(poll_map_status, 2000); }
    if (!voice_timer) { poll_voice_status(true); voice_timer = setInterval(poll_voice_status, 1000); }
}
function stop_polling()
{
    clearInterval(poll_timer); poll_timer = null;
    clearInterval(sensor_timer); sensor_timer = null;
    clearInterval(map_timer); map_timer = null;
    clearInterval(voice_timer); voice_timer = null;
}

async function poll_detection_data()
{
    try {
        var response = await fetch('/detection_data');
        var reply = await response.json();
        if (!reply.loaded) { return; }
        camera_fps.textContent = reply.fps + ' fps';
        // Keep the buttons in step with what the robot is really doing (unless a change is being sent)
        Object.values(detect_groups).forEach(function (group) {
            if (group.dataset.busy !== '1') { sync_group(group, reply.detectors); }
        });
        show_detection_data(reply.detectors, reply.data);
    } catch (error) {
        camera_fps.textContent = 'offline';
    }
}

function escape_html(text)
{
    var div = document.createElement('div');
    div.textContent = String(text);
    return div.innerHTML;
}
function chip(text, kind) { return '<span class="data-chip ' + (kind || '') + '">' + escape_html(text) + '</span>'; }
function nothing() { return '<span class="text-body-secondary">nothing found</span>'; }

// Turns each detector's data into a short readable line
var DESCRIBE = {
    detect_colour: function (data) {
        var colours = Object.keys(data);
        if (!colours.length) { return nothing(); }
        return colours.map(function (colour) {
            var c = data[colour], centre = c.rect ? c.rect[0] : ['?', '?'];
            var text = colour + ' at (' + centre[0] + ', ' + centre[1] + ') area ' + c.area;
            if (c.distance != null) { text += ' · ' + c.distance + 'mm'; }
            return chip(text, 'chip-found');
        }).join(' ');
    },
    detect_line: function (data) {
        if (!data.found) { return nothing(); }
        var parts = [];
        if (data.angle !== undefined) { parts.push(chip('angle ' + data.angle + '°', 'chip-found'), chip('offset ' + data.offset + 'px')); }
        if (data.segments && data.segments.length) { parts.push(chip(data.segments.length + ' straight lines', 'chip-found')); }
        if (data.crossing) { parts.push(chip('intersection at y=' + data.crossing.y, 'chip-found')); }
        return parts.join(' ');
    },
    detect_object: function (data) {
        var targets = data.targets || [];
        if (!targets.length) { return nothing(); }
        return targets.map(function (t) {
            var text = t.class + ' ' + Math.round(t.score * 100) + '%';
            if (t.distance != null) { text += ' · ' + t.distance + 'mm'; }
            return chip(text, 'chip-found');
        }).join(' ');
    },
    detect_face: function (data) {
        var faces = data.faces || [];
        if (!faces.length) { return nothing(); }
        return faces.map(function (f) {
            return chip('face at (' + f.center[0] + ', ' + f.center[1] + ') ' + Math.round(f.score * 100) + '%', 'chip-found');
        }).join(' ');
    },
    detect_pose: function (data) {
        var people = data.people || [];
        if (!people.length) { return nothing(); }
        var parts = [chip(people.length + (people.length == 1 ? ' person' : ' people'), 'chip-found')];
        (data.gestures || []).forEach(function (g) { parts.push(chip(g.replace(/_/g, ' '), 'chip-gesture')); });
        return parts.join(' ');
    },
    detect_hand: function (data) {
        var hands = data.hands || [];
        if (!hands.length) { return nothing(); }
        return hands.map(function (h) {
            var text = (h.side ? h.side + ' hand' : 'hand');
            if (h.fingers) { text += ', ' + h.fingers.length + ' fingers out'; }
            var parts = [chip(text, 'chip-found')];
            if (h.gesture) { parts.push(chip(h.gesture.replace(/_/g, ' '), 'chip-gesture')); }
            return parts.join(' ');
        }).join(' ');
    },
    detect_expression: function (data) {
        var faces = data.faces || [];
        if (!faces.length) { return nothing(); }
        var parts = [chip(faces.length + (faces.length == 1 ? ' face' : ' faces'), 'chip-found')];
        (data.expressions || []).forEach(function (e) { parts.push(chip(e.replace(/_/g, ' '), 'chip-gesture')); });
        return parts.join(' ');
    },
};
var DETECTOR_LABELS = { detect_colour: ['fa-palette', 'Colour'], detect_line: ['fa-route', 'Line'],
                    detect_object: ['fa-cube', 'Object'], detect_pose: ['fa-person-walking', 'Pose'],
                    detect_hand: ['fa-hand', 'Hand'], detect_expression: ['fa-face-grin', 'Expression'],
                    detect_face: ['fa-face-smile', 'Face'], detect_depth: ['fa-layer-group', 'Depth'] };

function show_detection_data(detectors, data)
{
    if (!detectors.length) {
        detection_data.innerHTML = '<p class="text-body-secondary mb-0">No detection running.</p>';
    } else {
        detection_data.innerHTML = detectors.map(function (detector) {
            var label = DETECTOR_LABELS[detector] || ['fa-eye', detector];
            var describe = DESCRIBE[detector] || function (d) { return escape_html(JSON.stringify(d)); };
            var body = detector in data ? describe(data[detector]) : '<span class="text-body-secondary">starting...</span>';
            return '<div class="data-row"><span class="data-label"><i class="fa-solid ' + label[0] + ' fa-fw"></i> ' +
                   label[1] + '</span><span class="data-values">' + body + '</span></div>';
        }).join('');
    }
    detection_raw.textContent = JSON.stringify(data, null, 2);
}

//---SENSORS CARD---------------------------------------------------------------------
var LOW_VOLTAGE = 7.0; // volts, the chip turns red below this

async function poll_sensor_data()
{
    try {
        var response = await fetch('/sensor_data');
        var reply = await response.json();
        if (reply.loaded) { show_sensor_data(reply); }
        else if (robot_loaded == 1 && reply.shutdown_reason) { robot_shut_itself_down(reply.shutdown_reason); }
    } catch (error) { }
}

// The robot shut itself down (e.g. a routine crashed): show why, and offer Load Robot again
function robot_shut_itself_down(reason)
{
    hide_dashboard();
    set_all_detection_buttons_off();
    robot_loaded = 0;
    shutdown_reason.textContent = reason;
    shutdown_alert.style.setProperty('display', 'flex', 'important');
}

function show_sensor_data(reply)
{
    show_face_tracking(reply.routine == 'face_tracking');
    var v = reply.voltage;
    var offline = reply.board_online === false; // the board's readings have stopped, so the voltage is an old one
    sensor_voltage.textContent = v == null ? 'no reading' : v.toFixed(2) + ' V' + (offline ? ' (old)' : '');
    sensor_voltage.className = 'data-chip' + (offline || (v != null && v < LOW_VOLTAGE) ? ' chip-low' : '');
    board_offline_alert.style.setProperty('display', offline ? 'flex' : 'none', 'important');

    var imu = reply.imu;
    if (!imu) {
        sensor_imu.innerHTML = '<span class="text-body-secondary">no reading</span>';
    } else {
        var deg = function (x) { return Math.round(x) + '°'; };
        var xyz = function (a) { return a.map(function (x) { return x.toFixed(1); }).join(', '); };
        sensor_imu.innerHTML = chip('roll ' + deg(imu.rpy[0])) + ' ' + chip('pitch ' + deg(imu.rpy[1])) + ' ' +
                               chip('yaw ' + deg(imu.rpy[2])) + ' ' + chip('accel ' + xyz(imu.accel) + ' m/s²') + ' ' +
                               chip('gyro ' + xyz(imu.gyro) + ' rad/s');
    }

    show_line_follower(reply.line);
}

// The 4 channel line follower: line.sensors is [far left, centre left, centre right, far right], true = sees the line
var SENSOR_NAMES = ['far left', 'centre left', 'centre right', 'far right'];
function show_line_follower(line)
{
    var sensors = line.sensors;
    line_sensors.querySelectorAll('.line-sensor').forEach(function (light, i) {
        light.classList.toggle('on', !!(sensors && sensors[i]));
    });
    if (!sensors) {
        line_sensors.setAttribute('aria-label', 'Line follower: no reading');
        sensor_line.innerHTML = '<span class="text-body-secondary">' + escape_html(line.error || 'no reading') + '</span>';
        return;
    }
    var seen = SENSOR_NAMES.filter(function (name, i) { return sensors[i]; });
    line_sensors.setAttribute('aria-label', 'Line follower: ' + (seen.length ? 'line under ' + seen.join(', ') : 'no line'));
    if (!line.on_line) {
        sensor_line.innerHTML = chip('no line under the robot');
        return;
    }
    var p = line.position, where = Math.abs(p) < 0.2 ? 'centred' : (p < 0 ? 'line to the left' : 'line to the right');
    var parts = [chip(where + ' (' + p.toFixed(2) + ')', 'chip-found')];
    if (line.junction) { parts.push(chip('junction', 'chip-gesture')); }
    sensor_line.innerHTML = parts.join(' ');
}

//---SLAM MAP CARD-------------------------------------------------------------------
// The map picture is a live stream (/mapfeed). The button starts and stops the SLAM program.
var map_state = 'off';   // off, starting, mapping, stopping or failed
function show_map_status(state)
{
    map_state = state;
    var looks = {
        off:      ['off',        'text-bg-secondary', 'fa-play', 'Start', 'btn-outline-success', 'Start mapping'],
        starting: ['starting...', 'text-bg-warning',  'fa-spinner fa-spin', 'Start', 'btn-outline-success', 'Starting mapping'],
        mapping:  ['mapping',    'text-bg-success',   'fa-stop', 'Stop', 'btn-outline-danger', 'Stop mapping'],
        stopping: ['stopping...', 'text-bg-warning',  'fa-spinner fa-spin', 'Stop', 'btn-outline-danger', 'Stopping mapping'],
        failed:   ['failed',     'text-bg-danger',    'fa-play', 'Start', 'btn-outline-success', 'Start mapping']
    }[state];
    map_status.textContent = looks[0];
    map_status.className = 'badge ms-auto ' + looks[1];
    map_toggle_button.innerHTML = '<i class="fa-solid ' + looks[2] + '" aria-hidden="true"></i> ' + looks[3];
    map_toggle_button.className = 'btn ' + looks[4];
    map_toggle_button.setAttribute('aria-label', looks[5]);
    map_toggle_button.title = looks[5];
    map_toggle_button.disabled = (state == 'starting' || state == 'stopping');
}

map_toggle_button.onclick = async function () {
    if (robot_loaded != 1 || map_toggle_button.disabled) { return; }
    if (map_state == 'mapping') {
        show_map_status('stopping');
        await post('/stop_mapping', {});
        show_map_status('off');
    } else {
        show_map_status('starting'); // can take up to 30 s while the SLAM program starts
        var reply = await post('/start_mapping', {});
        show_map_status(reply.status == 'Mapping' ? 'mapping' : 'failed');
    }
};

async function poll_map_status()
{
    if (map_state == 'starting' || map_state == 'stopping') { return; } // a change is being sent
    try {
        var response = await fetch('/map_status');
        var reply = await response.json();
        if (!reply.loaded) { return; }
        if (reply.status == 'Mapping') { show_map_status('mapping'); }
        else if (map_state == 'mapping') { show_map_status('off'); }
    } catch (error) { }
}

//---VOICE AGENT CARD-----------------------------------------------------------------
// The button turns listening on and off. Everything heard appears in the box as soon as it is understood,
// with the robot's reply added underneath once it is ready.
var voice_listening = false, voice_busy = false, voice_last_n = 0, voice_was_waiting = false;
function show_voice_status(listening, state)
{
    voice_listening = listening;
    voice_status.textContent = state;
    voice_status.className = 'badge ms-auto ' + (!listening ? 'text-bg-secondary' :
        (state == 'listening' || state == 'understanding' || state == 'thinking') ? 'text-bg-success' : 'text-bg-info');
    var label = listening ? 'Stop listening' : 'Start listening';
    voice_toggle_button.innerHTML = '<i class="fa-solid ' + (listening ? 'fa-microphone-slash' : 'fa-microphone') +
                                    '" aria-hidden="true"></i> ' + (listening ? 'Stop' : 'Listen');
    voice_toggle_button.className = 'btn ' + (listening ? 'btn-outline-danger' : 'btn-outline-success');
    voice_toggle_button.setAttribute('aria-label', label);
    voice_toggle_button.title = label;
}

voice_toggle_button.onclick = async function () {
    if (robot_loaded != 1 || voice_busy) { return; }
    voice_busy = true;
    voice_toggle_button.disabled = true;
    var reply = await post(voice_listening ? '/stop_listening' : '/start_listening', {});
    voice_busy = false;
    voice_toggle_button.disabled = false;
    if (reply) { show_voice_status(!!reply.listening, reply.listening ? 'starting...' : 'off'); }
};

function show_voice_transcript(lines)
{
    var newest = lines.length ? lines[lines.length - 1].n : 0;
    var waiting = lines.some(function (line) { return line.reply === null; });
    // Nothing new: no new lines, and no reply has arrived since last time (a "thinking..." line that is now answered)
    if (newest == voice_last_n && !waiting && !voice_was_waiting && voice_transcript.dataset.filled) { return; }
    voice_last_n = newest;
    voice_was_waiting = waiting;
    if (!lines.length) { return; }
    // Only jump to the bottom if the reader hasn't scrolled up to read older lines
    var at_bottom = voice_transcript.scrollHeight - voice_transcript.scrollTop - voice_transcript.clientHeight < 30;
    voice_transcript.innerHTML = lines.map(function (line) {
        var reply = line.reply === null ? '<span class="text-body-secondary">thinking...</span>' : escape_html(line.reply);
        var who = line.typed ? 'fa-keyboard' : 'fa-user'; // typed commands get a keyboard instead of a person
        return '<div class="voice-line"><div><span class="voice-time">' + escape_html(line.time) + '</span>' +
               '<i class="fa-solid ' + who + '" aria-hidden="true"></i> ' + escape_html(line.heard) + '</div>' +
               '<div class="voice-reply"><i class="fa-solid fa-robot" aria-hidden="true"></i> ' + reply + '</div></div>';
    }).join('');
    voice_transcript.dataset.filled = '1';
    if (at_bottom || !waiting) { voice_transcript.scrollTop = voice_transcript.scrollHeight; }
}

// A typed command goes to the same language model as speech; it and the reply show up in the box above
type_command_form.onsubmit = async function (event) {
    event.preventDefault();
    var text = type_command_input.value.trim();
    if (robot_loaded != 1 || !text) { return; }
    type_command_button.disabled = true;
    var reply = await post('/type_command', { text: text, speak: type_command_speak.checked });
    type_command_button.disabled = false;
    if (reply.message == 'sent') {
        type_command_input.value = '';
        voice_transcript.scrollTop = voice_transcript.scrollHeight;
        poll_voice_status();
    } else {
        voice_backends.textContent = reply.message;
    }
    type_command_input.focus();
};

async function poll_voice_status(with_backends)
{
    if (voice_busy) { return; } // a change is being sent
    try {
        var response = await fetch('/voice_status' + (with_backends === true ? '?backends=1' : ''));
        var reply = await response.json();
        if (!reply.loaded) { return; }
        if (!reply.available) {
            show_voice_status(false, 'unavailable');
            voice_toggle_button.disabled = true;
            return;
        }
        show_voice_status(reply.listening, reply.state);
        // Loudness: about 3000 is ordinary speech close to the microphone
        if (!mic_monitor) { voice_level.style.width = (reply.listening ? Math.min(100, reply.sound_level / 30) : 0) + '%'; }
        // The red line: speech quieter than this is ignored (the voice agent's min_command_level)
        voice_threshold.style.display = reply.min_command_level ? 'block' : 'none';
        voice_threshold.style.left = Math.min(100, (reply.min_command_level || 0) / 30) + '%';
        show_voice_transcript(reply.transcript);
        if (reply.backends) {
            var b = reply.backends;
            voice_backends.textContent = b.speech_to_text == 'none'
                ? "No speech to text available (install Moonshine or Vosk): only the wake word will be heard."
                : 'Speech to text: ' + b.speech_to_text + ' · understanding: ' + b.understanding + ' · voice: ' + b.voice;
        }
    } catch (error) { }
}

//---HEAR THE MICROPHONE-------------------------------------------------------------
// "Hear mic" streams the robot's microphone (raw 16 kHz, 16 bit mono from /micfeed) and plays it with Web Audio.
// Each piece is scheduled straight after the last; if playback falls more than half a second behind it skips ahead.
var mic_monitor = null;
var MIC_RATE = 16000, MIC_MAX_LAG = 0.5;
async function start_mic_monitor()
{
    if (mic_monitor || robot_loaded != 1) { return; }
    var context = new (window.AudioContext || window.webkitAudioContext)();
    var monitor = mic_monitor = { context: context, abort: new AbortController(), next: 0 };
    show_mic_monitor(true);
    try {
        var response = await fetch('/micfeed?t=' + Date.now(), { signal: monitor.abort.signal });
        if (response.status != 200 || !response.body) { throw new Error('no microphone'); }
        var reader = response.body.getReader(), leftover = null;
        while (mic_monitor === monitor) {
            var part = await reader.read();
            if (part.done) { break; }
            var bytes = part.value;
            if (leftover) { // a sample split across two pieces
                var joined = new Uint8Array(leftover.length + bytes.length);
                joined.set(leftover); joined.set(bytes, leftover.length); bytes = joined; leftover = null;
            }
            if (bytes.length % 2) { leftover = bytes.slice(-1); bytes = bytes.slice(0, -1); }
            if (bytes.length) { play_mic_samples(monitor, new Int16Array(bytes.buffer, bytes.byteOffset, bytes.length / 2)); }
        }
    } catch (error) { }
    if (mic_monitor === monitor) { stop_mic_monitor(); }
}
function play_mic_samples(monitor, samples)
{
    var context = monitor.context, buffer = context.createBuffer(1, samples.length, MIC_RATE);
    var floats = buffer.getChannelData(0), sum = 0;
    for (var i = 0; i < samples.length; i++) { floats[i] = samples[i] / 32768; sum += samples[i] * samples[i]; }
    voice_level.style.width = Math.min(100, Math.sqrt(sum / samples.length) / 30) + '%';
    var now = context.currentTime;
    if (monitor.next < now || monitor.next > now + MIC_MAX_LAG) { monitor.next = now + 0.05; }
    var source = context.createBufferSource();
    source.buffer = buffer;
    source.connect(context.destination);
    source.start(monitor.next);
    monitor.next += buffer.duration;
}
function stop_mic_monitor()
{
    var monitor = mic_monitor;
    mic_monitor = null;
    show_mic_monitor(false);
    if (!monitor) { return; }
    monitor.abort.abort(); // closes the stream, so the robot stops sending
    monitor.context.close();
    voice_level.style.width = '0%';
}
function show_mic_monitor(on)
{
    mic_monitor_button.className = 'btn btn-sm ' + (on ? 'btn-primary' : 'btn-outline-secondary');
    mic_monitor_button.setAttribute('aria-pressed', on ? 'true' : 'false');
}
mic_monitor_button.onclick = function () { if (mic_monitor) { stop_mic_monitor(); } else { start_mic_monitor(); } };

//---PICTURE AND FRAME RATE (under the camera view)-----------------------------------
// Auto exposure is bright but slow indoors; a short exposure with gamma turned up is fast. The settings are saved
// on the robot, so they come back next time it starts.
var picture_sliders = [exposure_slider, gamma_slider, brightness_slider];
function show_camera_settings(s)
{
    if (!s) { picture_note.textContent = "The camera settings can't be read."; return; }
    auto_exposure_switch.checked = s.auto_exposure;
    exposure_slider.value = s.exposure_ms;
    gamma_slider.value = s.gamma;
    brightness_slider.value = s.brightness;
    exposure_slider.disabled = s.auto_exposure; // the camera chooses the exposure itself
    show_slider_values();
    picture_note.textContent = '';
}
function show_slider_values()
{
    exposure_value.textContent = auto_exposure_switch.checked ? 'auto' : exposure_slider.value + ' ms';
    gamma_value.textContent = gamma_slider.value;
    brightness_value.textContent = brightness_slider.value;
}
async function load_camera_settings()
{
    try {
        var response = await fetch('/camera_settings');
        var reply = await response.json();
        if (reply.loaded) { show_camera_settings(reply.settings); }
    } catch (error) { }
}
async function send_camera_settings(fields)
{
    var reply = await post('/set_camera_settings', fields);
    if (reply && reply.settings) { show_camera_settings(reply.settings); }
    else if (reply) { picture_note.textContent = reply.message; }
}
camera_fast_button.onclick = function () { send_camera_settings({ preset: 'fast' }); };
camera_default_button.onclick = function () { send_camera_settings({ preset: 'default' }); };
auto_exposure_switch.onchange = function () {
    var fields = { auto_exposure: auto_exposure_switch.checked };
    if (!auto_exposure_switch.checked) { fields.exposure_ms = exposure_slider.value; }
    send_camera_settings(fields);
};
var picture_timer = null;
picture_sliders.forEach(function (slider) {
    slider.oninput = function () {
        show_slider_values();
        // Send it once the slider has stopped moving for a moment, not for every step
        clearTimeout(picture_timer);
        picture_timer = setTimeout(function () {
            var fields = {};
            fields[slider.dataset.setting] = slider.value;
            send_camera_settings(fields);
        }, 200);
    };
});

//---BRAIN (in the Voice Agent card)---------------------------------------------------
// The language model and its API key, and the speech engines. A saved key is never sent back to the page: the box
// shows only its first and last few characters as a hint. Leave the box empty to keep the saved key.
var llm_settings = null;
function fill_select(select, options, chosen)
{
    select.innerHTML = Object.keys(options).map(function (value) {
        return '<option value="' + escape_html(value) + '"' + (value == chosen ? ' selected' : '') + '>' +
               escape_html(options[value]) + '</option>';
    }).join('');
}
function show_provider(name)
{
    var p = llm_settings.providers[name];
    llm_model_row.style.display = (name == 'keywords') ? 'none' : '';
    llm_key_row.style.display = p.needs_key ? '' : 'none';
    llm_model.value = p.model;
    llm_model_list.innerHTML = p.models.map(function (m) { return '<option value="' + escape_html(m) + '">'; }).join('');
    llm_api_key.value = '';
    llm_api_key.placeholder = p.key_saved ? 'saved: ' + p.key_hint + ' (type a new key to replace it)' : 'paste your API key';
    llm_clear_key.disabled = !p.key_saved;
    llm_key_link.href = p.key_url || '#';
    llm_key_link.style.display = p.key_url ? '' : 'none';
}
function show_llm_settings(settings)
{
    llm_settings = settings;
    var names = {};
    Object.keys(settings.providers).forEach(function (k) { names[k] = settings.providers[k].name; });
    fill_select(llm_provider, names, settings.provider);
    show_provider(settings.provider);
    fill_select(stt_engine, settings.speech_to_text_options, settings.speech_to_text);
    fill_select(voice_engine, settings.voice_options, settings.voice);
    stop_word_switch.checked = settings.stop_word;
    var b = settings.backends;
    llm_note.textContent = 'In use: understanding ' + b.understanding + ' · speech to text ' + b.speech_to_text +
                           ' · voice ' + b.voice;
}
async function load_llm_settings()
{
    try {
        var response = await fetch('/llm_settings');
        var reply = await response.json();
        if (reply.loaded && reply.available) { show_llm_settings(reply.settings); }
        else if (reply.loaded) { llm_note.textContent = 'The voice agent is not running.'; }
    } catch (error) { }
}
async function send_llm_settings(fields)
{
    var reply = await post('/set_llm_settings', fields);
    if (reply && reply.settings) { show_llm_settings(reply.settings); }
    else if (reply) { llm_note.textContent = reply.message; }
    return reply;
}
llm_provider.onchange = function () { show_provider(llm_provider.value); llm_note.textContent = 'Press Save to use it.'; };
llm_form.onsubmit = async function (event) {
    event.preventDefault();
    llm_save.disabled = true;
    var fields = { provider: llm_provider.value, model: llm_model.value };
    if (llm_api_key.value.trim()) { fields.api_key = llm_api_key.value.trim(); }
    var reply = await send_llm_settings(fields);
    llm_save.disabled = false;
    if (reply && reply.settings) { llm_note.textContent = 'Saved. ' + llm_note.textContent; }
};
llm_clear_key.onclick = async function () {
    if (!confirm('Remove the saved API key for ' + llm_settings.providers[llm_provider.value].name + '?')) { return; }
    await send_llm_settings({ provider: llm_provider.value, clear_key: 'true' });
};
llm_test.onclick = async function () {
    llm_test.disabled = true;
    llm_note.textContent = 'Asking the language model...';
    var reply = await post('/test_llm', {});
    llm_test.disabled = false;
    llm_note.textContent = reply.ok ? 'OK (' + reply.seconds + ' s, ' + reply.model + '): "' + reply.message + '"'
                                    : 'Failed: ' + reply.message;
};
stt_engine.onchange = function () { send_llm_settings({ speech_to_text: stt_engine.value }); };
voice_engine.onchange = function () { send_llm_settings({ voice: voice_engine.value }); };
stop_word_switch.onchange = function () { send_llm_settings({ stop_word: stop_word_switch.checked }); };

//---VOICE AND VOLUME (in the Voice Agent card)---------------------------------------
// The dropdown lists the Piper voices installed on the robot. "Say" speaks the test phrase with the chosen voice
// (always with Piper, even if an OpenAI key is set). The slider sets the WonderEcho speaker volume.
async function load_voice_settings()
{
    try {
        var response = await fetch('/voice_settings');
        var reply = await response.json();
        if (!reply.loaded) { return; }
        if (!reply.available) {
            piper_voice_select.innerHTML = '<option value="">voice agent not running</option>';
            piper_voice_select.disabled = test_phrase_button.disabled = true;
            return;
        }
        if (!reply.voices.length) {
            piper_voice_select.innerHTML = '<option value="">no Piper voices installed</option>';
        } else {
            piper_voice_select.innerHTML = reply.voices.map(function (v) {
                var label = v.speaker + ' - ' + v.accent + (v.quality ? ' (' + v.quality + ')' : '');
                return '<option value="' + escape_html(v.name) + '"' + (v.name == reply.voice ? ' selected' : '') + '>' +
                       escape_html(label) + '</option>';
            }).join('');
        }
        if (reply.volume !== null && reply.volume !== undefined) { show_volume(reply.volume); }
        voice_settings_note.textContent = (reply.voices.length < 2)
            ? 'Add more voices with: python3 -m piper.download_voices --download-dir ~/.local/share/piper en_US-lessac-medium'
            : 'The robot speaks with this voice when "Speak with" is set to Piper.';
    } catch (error) { }
}

piper_voice_select.onchange = async function () {
    if (!piper_voice_select.value) { return; }
    var reply = await post('/set_piper_voice', { voice: piper_voice_select.value });
    if (reply && reply.message != 'voice changed') { voice_settings_note.textContent = reply.message; }
};

test_phrase_form.onsubmit = async function (event) {
    event.preventDefault();
    if (robot_loaded != 1 || !test_phrase_input.value.trim()) { return; }
    test_phrase_button.disabled = true;
    await post('/say_test_phrase', { text: test_phrase_input.value, voice: piper_voice_select.value });
    test_phrase_button.disabled = false;
};

function show_volume(volume)
{
    volume_slider.value = volume;
    volume_value.textContent = volume + '%';
}
var volume_timer = null;
volume_slider.oninput = function () {
    volume_value.textContent = volume_slider.value + '%';
    // Send it once the slider has stopped moving for a moment, not for every step
    clearTimeout(volume_timer);
    volume_timer = setTimeout(async function () {
        var reply = await post('/set_volume', { volume: volume_slider.value });
        if (reply && typeof reply.volume == 'number') { show_volume(reply.volume); }
    }, 150);
};

//---START----------------------------------------------------------------------------
//hide or show dashboard based on initial value from server on page load
if (robot_loaded == 1) {
    show_dashboard();
} else {
    hide_dashboard();
}
