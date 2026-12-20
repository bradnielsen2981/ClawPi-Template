/* The Robot Tester card on the Dashboard (templates/parts/tester_card.html, routes/tester.py): test a routine from the
   robot_routines folder by itself, or behaviours from the robot_behaviours folder together in order of importance.
   Needs robot_common.js. */

var tester_routines = [];      // [{name, description, settings: [{name, kind, default, help, choices, required}]}]
var tester_behaviour_list = []; // in order: [{name, on, changed: {setting: value}, about: what /tester/list said}]
var tester_mode = 'routines';  // or 'behaviours'
var tester_running = false, tester_paused = false, tester_busy = false; // busy: waiting for a reply to Play or Reload

function spoken_name(name) { return name.replace(/_/g, ' '); }

//---THE LIST AND THE SETTINGS FORM---------------------------------------------------
function show_tester_lists(reply)
{
    if (!reply.routines) { return; }
    var chosen = tester_select.value;
    tester_routines = reply.routines;
    tester_select.replaceChildren();
    tester_routines.forEach(function (routine) { tester_select.add(new Option(spoken_name(routine.name), routine.name)); });
    if (tester_routines.some(function (routine) { return routine.name == chosen; })) { tester_select.value = chosen; }
    show_tester_routine();
    order_behaviours(reply.behaviours);

    tester_errors.replaceChildren();
    tester_errors.hidden = !reply.errors.length;
    if (reply.errors.length) {
        var heading = document.createElement('strong');
        heading.textContent = 'These files have a mistake in them, so they were left out:';
        var list = document.createElement('ul');
        list.className = 'mb-0';
        reply.errors.forEach(function (error) {
            var item = document.createElement('li');
            item.textContent = error.folder + '/' + error.file + (error.line ? ', line ' + error.line : '') + ': ' + error.message;
            list.append(item);
        });
        tester_errors.append(heading, list);
    }
    show_tester_buttons();
}

function chosen_routine()
{
    return tester_routines.find(function (routine) { return routine.name == tester_select.value; });
}

// Fills box with one field for each setting. values holds any that were changed before: {name: value}
function show_settings(box, settings, prefix, values)
{
    box.replaceChildren();
    settings.forEach(function (setting) {
        var id = prefix + setting.name, part = document.createElement('div');
        var label = document.createElement('label'), field;
        label.htmlFor = id;
        label.className = 'form-label mb-1';
        label.textContent = spoken_name(setting.name) + (setting.required ? ' (needed)' : '');
        if (setting.kind == 'bool') {
            field = document.createElement('input');
            field.type = 'checkbox';
            field.className = 'form-check-input d-block';
        } else if (setting.choices.length) {
            field = document.createElement('select');
            field.className = 'form-select';
            setting.choices.forEach(function (choice) { field.add(new Option(choice, choice)); });
        } else {
            field = document.createElement('input');
            field.type = setting.kind == 'number' ? 'number' : 'text';
            if (setting.kind == 'number') { field.step = 'any'; }
            field.className = 'form-control';
            if (setting.kind == 'list') { field.placeholder = 'separate with commas'; }
            else if (setting.default == null) { field.placeholder = 'default'; }
        }
        var start = setting.default == null ? '' : setting.kind == 'list' ? setting.default.join(', ') : setting.default;
        var value = values && values[setting.name] !== undefined ? values[setting.name] : start;
        if (setting.kind == 'bool') { field.checked = !!value; } else { field.value = value; }
        field.id = id;
        field.dataset.setting = setting.name;
        field.dataset.start = setting.kind == 'bool' ? !!setting.default : start;
        part.append(label, field);
        if (setting.help) {
            var help = document.createElement('small');
            help.className = 'd-block text-body-secondary mt-1';
            help.textContent = setting.help;
            part.append(help);
        }
        box.append(part);
    });
}

// What is in the fields: {name: value}. changed_only leaves out the ones that still have their default.
function read_settings(box, changed_only)
{
    var values = {};
    box.querySelectorAll('[data-setting]').forEach(function (field) {
        var value = field.type == 'checkbox' ? field.checked : field.value;
        if (!changed_only || String(value) != String(field.dataset.start)) { values[field.dataset.setting] = value; }
    });
    return values;
}

function show_tester_routine()
{
    var routine = chosen_routine();
    tester_description.textContent = routine ? routine.description : 'There are no routines in the robot_routines folder.';
    show_settings(tester_settings, routine ? routine.settings : [], 'tester_setting_');
}
tester_select.onchange = show_tester_routine;

//---THE BEHAVIOURS, IN ORDER OF IMPORTANCE-------------------------------------------
// The mode, the ticks, the order and any changed settings are remembered in this browser
var TESTER_MEMORY = 'robot_tester';
function remember_tester()
{
    var list = tester_behaviour_list.map(function (b) { return { name: b.name, on: b.on, changed: b.changed }; });
    try { localStorage.setItem(TESTER_MEMORY, JSON.stringify({ mode: tester_mode, behaviours: list })); } catch (error) { }
}
function remembered_tester()
{
    try { return JSON.parse(localStorage.getItem(TESTER_MEMORY)) || {}; } catch (error) { return {}; }
}

// Puts the behaviours found in the folder in the remembered order. New ones go in their usual place: above the goals,
// or at the end if they are goals themselves.
function order_behaviours(found)
{
    var saved = remembered_tester().behaviours || [], list = [];
    saved.forEach(function (old) {
        var about = found.find(function (b) { return b.name == old.name; });
        if (about) { list.push({ name: about.name, on: !!old.on, changed: old.changed || {}, about: about }); }
    });
    found.forEach(function (about) {
        if (list.some(function (b) { return b.name == about.name; })) { return; }
        var first_goal = list.findIndex(function (b) { return b.about.goal; });
        var place = about.goal || first_goal < 0 ? list.length : first_goal;
        list.splice(place, 0, { name: about.name, on: false, changed: {}, about: about });
    });
    tester_behaviour_list = list;
    show_behaviours();
}

function icon_button(icon, label, action)
{
    var button = document.createElement('button'), picture = document.createElement('i');
    button.type = 'button';
    button.className = 'btn btn-sm btn-outline-secondary';
    button.title = label;
    button.setAttribute('aria-label', label);
    picture.className = 'fa-solid ' + icon;
    picture.setAttribute('aria-hidden', 'true');
    button.append(picture);
    button.onclick = action;
    return button;
}

function show_behaviours()
{
    tester_behaviours.replaceChildren();
    tester_behaviour_list.forEach(function (behaviour, place) {
        var row = document.createElement('li'), top = document.createElement('div');
        var label = document.createElement('label'), tick = document.createElement('input');
        row.dataset.behaviour = behaviour.name;
        top.className = 'd-flex align-items-center gap-2';
        tick.type = 'checkbox';
        tick.className = 'form-check-input mt-0';
        tick.checked = behaviour.on;
        tick.onchange = function () { behaviour.on = tick.checked; behaviours_changed(); };
        label.className = 'd-flex align-items-center gap-2 flex-grow-1';
        label.append(tick, spoken_name(behaviour.name) + (behaviour.about.goal ? ' (goal)' : ''));
        var up = icon_button('fa-arrow-up', 'Make ' + spoken_name(behaviour.name) + ' more important', function () { move_behaviour(place, -1); });
        var down = icon_button('fa-arrow-down', 'Make ' + spoken_name(behaviour.name) + ' less important', function () { move_behaviour(place, 1); });
        up.dataset.end = place == 0 ? '1' : '';
        down.dataset.end = place == tester_behaviour_list.length - 1 ? '1' : '';
        top.append(label, up, down);

        var about = document.createElement('small');
        about.className = 'd-block text-body-secondary';
        about.textContent = behaviour.about.description;
        row.append(top, about);
        if (behaviour.about.settings.length) {
            var details = document.createElement('details'), summary = document.createElement('summary');
            var box = document.createElement('div');
            summary.className = 'small';
            summary.textContent = 'Settings';
            box.className = 'tester-settings mt-2';
            show_settings(box, behaviour.about.settings, 'tester_' + behaviour.name + '_', behaviour.changed);
            box.onchange = function () { behaviour.changed = read_settings(box, true); remember_tester(); };
            details.append(summary, box);
            row.append(details);
        }
        tester_behaviours.append(row);
    });
    behaviours_changed();
}

function move_behaviour(place, step)
{
    var moved = tester_behaviour_list.splice(place, 1)[0];
    tester_behaviour_list.splice(place + step, 0, moved);
    show_behaviours();
    remember_tester();
}

function chosen_behaviours() { return tester_behaviour_list.filter(function (b) { return b.on; }); }

// A goal always wants the robot, so nothing below it ever gets a turn until it has finished
function behaviours_changed()
{
    var blocked = [], goal = null;
    chosen_behaviours().forEach(function (b) {
        if (b.about.goal) { goal = goal || b; }
        else if (goal && b.about.uses_wheels) { blocked.push(spoken_name(b.name)); }
    });
    tester_order_warning.hidden = !blocked.length;
    if (blocked.length) {
        tester_order_warning.textContent = 'Because ' + spoken_name(goal.name) + ' is higher, ' + blocked.join(' and ') +
            ' can\'t interrupt it. Move ' + spoken_name(goal.name) + ' down to be protected.';
    }
    remember_tester();
    show_tester_buttons();
}

function show_tester_mode(mode)
{
    tester_mode = mode;
    var behaviours = mode == 'behaviours';
    tester_routines_part.hidden = behaviours;
    tester_behaviours_part.hidden = !behaviours;
    [[tester_routines_button, !behaviours], [tester_behaviours_button, behaviours]].forEach(function (pair) {
        pair[0].classList.toggle('active', pair[1]);
        pair[0].setAttribute('aria-pressed', pair[1] ? 'true' : 'false');
    });
    show_tester_buttons();
}
async function change_tester_mode(mode)
{
    if (mode == tester_mode) { return; }
    show_tester_mode(mode);
    remember_tester();
    if (tester_running) { show_run_state(await post('/stop', {})); } // changing over stops whatever is running
}
tester_routines_button.onclick = function () { change_tester_mode('routines'); };
tester_behaviours_button.onclick = function () { change_tester_mode('behaviours'); };

//---PLAY, PAUSE, RESUME AND RELOAD---------------------------------------------------
function show_tester_buttons()
{
    var ready = tester_mode == 'behaviours' ? chosen_behaviours().length : tester_routines.length;
    tester_play_button.disabled = tester_busy || tester_running || !ready;
    tester_pause_button.disabled = !tester_running || tester_paused;
    tester_resume_button.disabled = !tester_running || !tester_paused;
    tester_reload_button.disabled = tester_busy || tester_running;
    tester_select.disabled = tester_running;
    tester_settings.querySelectorAll('[data-setting]').forEach(function (field) { field.disabled = tester_running; });
    tester_behaviours.querySelectorAll('input, select').forEach(function (field) { field.disabled = tester_running; });
    tester_behaviours.querySelectorAll('button').forEach(function (button) { button.disabled = tester_running || !!button.dataset.end; });
}

// state comes from robot.run_state(): the same for something started here, by voice or in code
run_state_hooks.push(function (state) {
    var was_running = tester_running;
    tester_running = !!state.running;
    tester_paused = !!state.pause_reason;
    show_tester_buttons();
    tester_status.textContent = !state.running ? 'stopped' : state.pause_reason ? 'paused' : 'running';
    tester_status.className = 'badge ms-auto ' + (!state.running ? 'text-bg-secondary' : state.pause_reason ? 'text-bg-warning' : 'text-bg-success');
    if (state.running) {
        tester_message.textContent = state.pause_reason == 'manual driving' ?
            'Paused: you drove the robot by hand. Press Resume to carry on with ' + spoken_name(state.running) + '.' :
            (state.pause_reason ? 'Paused: ' : 'Running: ') + spoken_name(state.running);
        if (!state.pause_reason && state.behaviours && state.behaviours.length) {
            tester_message.textContent = state.in_control ?
                'In control: ' + spoken_name(state.in_control) + (state.reason ? ' (' + state.reason + ')' : '') :
                'Watching: no behaviour wants control at the moment';
        }
    } else if (was_running) {
        tester_message.textContent = state.last ? spoken_name(state.last.name) + ' ' + state.last.result : '';
    }
    tester_behaviours.querySelectorAll('li').forEach(function (row) {
        row.classList.toggle('in-control', !!state.in_control && row.dataset.behaviour == state.in_control);
    });
});

tester_form.onsubmit = async function (event) {
    event.preventDefault();
    if (tester_play_button.disabled) { return; }
    end_hold();
    var fields;
    if (tester_mode == 'behaviours') {
        var chosen = chosen_behaviours().map(function (b) { return { name: b.name, settings: b.changed }; });
        fields = { mode: 'behaviours', behaviours: JSON.stringify(chosen) };
    } else {
        fields = { mode: 'routines', name: tester_select.value, settings: JSON.stringify(read_settings(tester_settings)) };
    }
    tester_busy = true;
    show_tester_buttons();
    tester_message.textContent = 'Starting...';
    var reply = await post('/tester/play', fields);
    tester_busy = false;
    show_tester_buttons();
    show_run_state(reply);
    if (reply.message != 'playing') { tester_message.textContent = reply.message; }
    else if (!reply.running && reply.last) { // it has already finished
        tester_message.textContent = spoken_name(reply.last.name) + ' ' + reply.last.result;
    }
};
tester_pause_button.onclick = async function () { show_run_state(await post('/pause', {})); };
tester_resume_button.onclick = async function () { end_hold(); show_run_state(await post('/resume', {})); };

tester_reload_button.onclick = async function () {
    tester_busy = true;
    show_tester_buttons();
    var reply = await post('/tester/reload', {});
    tester_busy = false;
    show_tester_lists(reply);
    show_run_state(reply);
    tester_message.textContent = reply.message == 'reloaded' ? 'Files reloaded.' : reply.message;
};

show_tester_mode(remembered_tester().mode == 'behaviours' ? 'behaviours' : 'routines');
on_robot_shown(async function () {
    tester_message.textContent = '';
    try {
        var response = await fetch('/tester/list');
        show_tester_lists(await response.json());
    } catch (error) { }
});
on_robot_hidden(function () { show_run_state({ running: null, pause_reason: null, last: null }); });
