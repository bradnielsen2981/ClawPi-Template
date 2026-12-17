/* Shared by the Dashboard (dashboard.js) and the Configure Robot page (config.js): loading and shutting down the
   robot, the camera view, camera tilt and pan, the detection buttons and their Detection Data dropdown.
   A page's own scripts add their cards with on_robot_shown(), on_robot_hidden() and add_poller(), and the last
   script on the page calls start_page(). */

//---PAGE HOOKS-----------------------------------------------------------------------
var robot_shown_hooks = [], robot_hidden_hooks = [], pollers = [];
function on_robot_shown(fn) { robot_shown_hooks.push(fn); }   // fn() when the robot's cards appear
function on_robot_hidden(fn) { robot_hidden_hooks.push(fn); } // fn() when they are hidden (shutdown, not loaded)
// fn() is called every ms milliseconds while the robot is loaded (the first time with true)
function add_poller(fn, ms) { pollers.push({ fn: fn, ms: ms, timer: null }); }

// Shows the robot's cards if it is loaded, otherwise Load Robot. Call it once, after every script has its hooks in.
function start_page()
{
    if (robot_loaded == 1) { show_dashboard(); } else { hide_dashboard(); }
}

//---LOAD AND SHUTDOWN THE ROBOT------------------------------------------------------
// The camera, cards and controls (#dashboard and every .robot-only element) only show once the robot has finished
// loading. Elements with .robot-off show only while it is not loaded.
function show_robot_parts(loaded)
{
    document.querySelectorAll('.robot-only').forEach(function (el) { el.style.display = loaded ? '' : 'none'; });
    document.querySelectorAll('.robot-off').forEach(function (el) { el.style.display = loaded ? 'none' : ''; });
}
function hide_dashboard()
{
    dashboard.style.display = "none";
    show_robot_parts(false);
    board_offline_alert.style.setProperty('display', 'none', 'important');
    stop_video_feed();
    colour_mask_button.hidden = true;
    end_hold();
    load_robot_button.style.display = "inline-flex";
    robot_buttons.style.display = "none";
    shutdown_robot_button.style.display = "none";
    stop_polling();
    robot_hidden_hooks.forEach(function (fn) { fn(); });
}
function show_dashboard()
{
    loader.style.display = 'none';
    dashboard.style.display = "";
    show_robot_parts(true);
    start_video_feed();
    robot_buttons.style.display = "flex";
    shutdown_robot_button.style.display = "inline-flex";
    load_robot_button.style.display = "none";
    start_polling();
    robot_shown_hooks.forEach(function (fn) { fn(); });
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
var face_tracking_on = false;
// face_tracking_on follows the robot's routine (from /sensor_data). There is no Track face button on the pages any
// more (tracking is started by voice); the code below still drives one if a page adds it back.
var face_tracking_button = document.getElementById('face_tracking_button');
function show_face_tracking(on)
{
    face_tracking_on = on;
    if (!face_tracking_button) { return; }
    face_tracking_button.className = 'btn ' + (on ? 'btn-primary' : 'btn-outline-primary');
    face_tracking_button.innerHTML = '<i class="fa-solid ' + (on ? 'fa-stop' : 'fa-face-smile') +
                                     '" aria-hidden="true"></i> ' + (on ? 'Stop tracking' : 'Track face');
    face_tracking_button.setAttribute('aria-label', on ? 'Stop face tracking' : 'Start face tracking');
}
if (face_tracking_button) face_tracking_button.onclick = async function () {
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
camera_centre_button.onclick = async function () {
    end_hold();
    await post('/camera_centre', {});
};

// The camera button saves the picture on the robot (static/photos); a "saved" link opens it for a few seconds
var photo_timer = null;
save_photo_button.onclick = async function () {
    save_photo_button.disabled = true;
    var reply = await post('/save_photo', {});
    save_photo_button.disabled = false;
    clearTimeout(photo_timer);
    if (reply.url) {
        photo_link.href = reply.url;
        photo_link.textContent = 'saved';
        save_photo_button.classList.replace('btn-outline-secondary', 'btn-success');
    } else {
        photo_link.removeAttribute('href');
        photo_link.textContent = reply.message;
    }
    photo_link.hidden = false;
    photo_timer = setTimeout(function () {
        photo_link.hidden = true;
        save_photo_button.classList.replace('btn-success', 'btn-outline-secondary');
    }, 6000);
};

// The camera picture: one video stream, opened when the robot is shown and kept open until it is hidden.
// A new address each time: with the same address the browser reuses the picture it already has (the last frame
// before shutdown) instead of opening a new video stream.
function start_video_feed()
{
    stop_video_feed();
    videofeed.innerHTML = '<img src="/videofeed?t=' + Date.now() + '" class="videofeed" alt="Robot camera">' +
                          '<img class="videofeed" hidden alt="Colour detection mask">';
}
function stop_video_feed()
{
    show_colour_mask(false);
    // Clearing src closes the stream now; only removing the img can leave it open, using up one of the browser's
    // few connections to the robot (too many and new pictures wait forever: the camera view freezes)
    videofeed.querySelectorAll('img').forEach(function (img) { img.src = 'data:,'; });
    videofeed.innerHTML = ' ';
}

// Colour mask: only shown while colour detection is on. It covers the camera picture with the detector's black and
// white mask (white = any colour it is looking for). The video stream underneath keeps running; the mask is fetched
// one picture at a time while it is shown, so switching back and forth never opens new connections.
var COLOUR_MASK_INTERVAL_MS = 150;
var colour_mask_on = false, colour_mask_loop = 0, colour_mask_url = null;
function show_colour_mask(on)
{
    colour_mask_on = on;
    var mask = videofeed.querySelectorAll('img')[1];
    if (mask && !on) { mask.hidden = true; } // shown again once its first picture arrives
    if (on) { run_colour_mask(++colour_mask_loop); }
    else {
        colour_mask_loop++; // stops the loop
        if (colour_mask_url) { URL.revokeObjectURL(colour_mask_url); colour_mask_url = null; }
        if (mask) { mask.removeAttribute('src'); }
    }
    colour_mask_button.classList.toggle('btn-success', on);
    colour_mask_button.classList.toggle('btn-outline-secondary', !on);
    colour_mask_button.setAttribute('aria-pressed', on ? 'true' : 'false');
}
colour_mask_button.onclick = function () { show_colour_mask(!colour_mask_on); };
async function run_colour_mask(id)
{
    while (colour_mask_loop == id && robot_loaded == 1) {
        if (!document.hidden) {
            try {
                var response = await fetch('/colourmaskpicture?t=' + Date.now());
                var mask = videofeed.querySelectorAll('img')[1];
                if (colour_mask_loop != id) { break; }
                if (response.status == 200 && mask) {
                    var old = colour_mask_url;
                    colour_mask_url = URL.createObjectURL(await response.blob());
                    mask.src = colour_mask_url;
                    mask.hidden = false;
                    if (old) { URL.revokeObjectURL(old); }
                }
            } catch (error) { }
        }
        await new Promise(function (resolve) { setTimeout(resolve, COLOUR_MASK_INTERVAL_MS); });
    }
}

//---HOLD-DOWN BUTTONS (movement, claw, camera)---------------------------------------
// While a .hold-btn is held its action is sent every HOLD_RESEND_MS. Letting go sends /release (stop).
// If the robot hears nothing for 1.5 seconds it stops by itself, so a lost release can't leave it running.
var HOLD_RESEND_MS = 500;
var held = null;              // {button, timer} of the button being held
var hold_seq = Date.now();    // numbers every hold/release so the robot ignores one that arrives late

async function send_hold(url, fields)
{
    fields.seq = ++hold_seq;
    return await post(url, fields);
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

// The Colour mask button follows colour detection; turning detection off goes back to the camera picture
function sync_colour_mask_button(detectors)
{
    var colour_on = detectors.includes('detect_colour');
    colour_mask_button.hidden = !colour_on;
    if (!colour_on && colour_mask_on) { show_colour_mask(false); }
}

//---DETECTION DATA CARD--------------------------------------------------------------
var detection_hooks = []; // fn(active detector names) after every detection data poll (e.g. config.js)
function start_polling()
{
    pollers.forEach(function (p) { if (!p.timer) { p.fn(true); p.timer = setInterval(p.fn, p.ms); } });
}
function stop_polling()
{
    pollers.forEach(function (p) { clearInterval(p.timer); p.timer = null; });
}
add_poller(poll_detection_data, 500);

async function poll_detection_data()
{
    try {
        var response = await fetch('/detection_data');
        var reply = await response.json();
        if (!reply.loaded) { return; }
        // Keep the buttons in step with what the robot is really doing (unless a change is being sent)
        Object.values(detect_groups).forEach(function (group) {
            if (group.dataset.busy !== '1') { sync_group(group, reply.detectors); }
        });
        sync_colour_mask_button(reply.detectors);
        show_detection_data(reply.detectors, reply.data);
        detection_hooks.forEach(function (fn) { fn(reply.detectors); });
    } catch (error) { }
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

//---ROBOT STATE (from /sensor_data)-------------------------------------------------
// Polled every second: keeps the face tracking button in step, shows the motor board alert, and notices when the
// robot has shut itself down. The Dashboard's Sensors card gets the same reply through sensor_hooks.
var sensor_hooks = [];
add_poller(poll_sensor_data, 1000);

async function poll_sensor_data()
{
    try {
        var response = await fetch('/sensor_data');
        var reply = await response.json();
        if (reply.loaded) {
            show_face_tracking(reply.routine == 'face_tracking');
            // the board's readings have stopped (its ROS node is down)
            board_offline_alert.style.setProperty('display', reply.board_online === false ? 'flex' : 'none', 'important');
            sensor_hooks.forEach(function (fn) { fn(reply); });
        }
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
