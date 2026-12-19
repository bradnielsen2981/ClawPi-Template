/* The Configure Robot page's settings cards (Detector, Movement and General Settings). Each .config-setting is one
   row of the database's config table: a change is sent to /set_config, which saves it and applies it to the robot
   straight away. Needs robot_common.js, camera_settings.js and voice_card.js (loaded first). */

//---SETTINGS FROM THE CONFIG TABLE---------------------------------------------------
var CONFIG_SEND_DELAY_MS = 300; // a slider is sent once it has stopped moving for this long, not on every step

function setting_input(row) { return row.querySelector('.config-input'); }

// Where a setting's message goes: the note at the bottom of its card
function setting_note(row)
{
    return row.closest('.card').querySelector('.config-note');
}

function format_setting(row, value)
{
    if (value === null || value === undefined || value === '') { return '-'; }
    return String(value);
}

// Shows a value from the server (e.g. after clamping to min/max, or a reset)
function show_setting(row, value)
{
    var input = setting_input(row);
    if (row.dataset.datatype === 'bool') { input.checked = !!value; }
    else { input.value = value; }
    var label = row.querySelector('.config-value');
    if (label) { label.textContent = format_setting(row, value); }
}

function input_value(row)
{
    var input = setting_input(row);
    return row.dataset.datatype === 'bool' ? (input.checked ? 'true' : 'false') : input.value;
}

async function send_setting(row)
{
    var note = setting_note(row);
    var reply = await post('/set_config', { key: row.dataset.key, value: input_value(row) });
    if (reply.message === 'saved') {
        show_setting(row, reply.value);
        if (note) { note.textContent = ''; }
    } else if (note) {
        note.textContent = row.dataset.key + ': ' + reply.message;
    }
}

function find_setting(key)
{
    return document.querySelector('.config-setting[data-key="' + key + '"]');
}

document.querySelectorAll('.config-setting').forEach(function (row) {
    var input = setting_input(row), timer = null;
    if (input.type === 'range') {
        input.addEventListener('input', function () {
            row.querySelector('.config-value').textContent = format_setting(row, input.value);
            clearTimeout(timer);
            timer = setTimeout(function () { send_setting(row); }, CONFIG_SEND_DELAY_MS);
        });
    } else {
        // switches, dropdowns and text boxes: sent when changed (a text box when you leave it or press Enter)
        input.addEventListener('change', function () { send_setting(row); });
    }
    row.querySelector('.config-reset').addEventListener('click', async function () {
        var reply = await post('/reset_config', { key: row.dataset.key });
        if (reply.values && row.dataset.key in reply.values) { show_setting(row, reply.values[row.dataset.key]); }
        else { var note = setting_note(row); if (note) { note.textContent = reply.message; } }
    });
});

document.querySelectorAll('.config-reset-all').forEach(function (button) {
    button.addEventListener('click', async function () {
        if (!confirm('Put every ' + button.dataset.type + ' setting back to its default?')) { return; }
        var reply = await post('/reset_config', { type: button.dataset.type });
        if (!reply.values) { return; }
        Object.keys(reply.values).forEach(function (key) {
            var row = find_setting(key);
            if (row) { show_setting(row, reply.values[key]); }
        });
    });
});

//---OPEN THE GROUPS OF THE DETECTORS THAT ARE ON-------------------------------------
// A detector's settings group opens when the detector is turned on and shows an "on" badge while it runs.
// It is never closed for you, so a group you opened stays open.
var detectors_on = [];
detection_hooks.push(function (detectors) {
    document.querySelectorAll('.config-group[data-detector]').forEach(function (group) {
        var name = group.dataset.detector, on = detectors.includes(name);
        group.querySelector('.config-running').hidden = !on;
        if (on && !detectors_on.includes(name)) { group.open = true; }
    });
    detectors_on = detectors.slice();
});
on_robot_hidden(function () {
    detectors_on = [];
    document.querySelectorAll('.config-running').forEach(function (badge) { badge.hidden = true; });
});

//---START----------------------------------------------------------------------------
start_page();
