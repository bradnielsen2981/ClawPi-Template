/* The Colour Calibration card (Configure Robot page). Every change goes to the camera straight away (the preview and
   detection use it at once); Save writes all the colours to lab_config.yaml. Needs robot_common.js. */

//---COLOUR CALIBRATION CARD----------------------------------------------------------
var LAB_CHANNELS = ['l', 'a', 'b'];
var lab_colours = {};      // name -> {min: [L, a, b], max: [L, a, b]}, as the camera has them
var LAB_SEND_DELAY_MS = 150;
var lab_timer = null;

function lab_colour() { return lab_colour_select.value; }

function lab_note_text(text) { lab_note.textContent = text || ''; }

// Shows the server's reply: the colours, whether they are saved, and the backups
function show_lab_reply(reply, keep)
{
    if (!reply || !reply.colours) { lab_note_text(reply && reply.message); return; }
    lab_colours = reply.colours;
    lab_unsaved.hidden = !reply.unsaved;
    var names = Object.keys(lab_colours).sort();
    var chosen = keep && lab_colours[keep] ? keep : (lab_colours[lab_colour()] ? lab_colour() : names[0]);
    lab_colour_select.innerHTML = names.map(function (name) {
        return '<option value="' + escape_html(name) + '"' + (name == chosen ? ' selected' : '') + '>' +
               escape_html(name.replace(/_/g, ' ')) + '</option>';
    }).join('');
    lab_backup_select.innerHTML = reply.backups.length
        ? reply.backups.map(function (b) { return '<option value="' + escape_html(b) + '">' + escape_html(b.replace('lab_config.yaml.bak-', '')) + '</option>'; }).join('')
        : '<option value="">no backups yet</option>';
    lab_backup_button.disabled = !reply.backups.length;
    show_lab_sliders();
    if (reply.message && reply.message != 'ok' && reply.message != 'changed') { lab_note_text(reply.message); }
}

function show_lab_sliders()
{
    var range = lab_colours[lab_colour()];
    LAB_CHANNELS.forEach(function (ch, i) {
        var low = document.getElementById('lab_' + ch + '_min'), high = document.getElementById('lab_' + ch + '_max');
        low.disabled = high.disabled = !range;
        if (range) { low.value = range.min[i]; high.value = range.max[i]; }
    });
    show_lab_values();
}

function show_lab_values()
{
    LAB_CHANNELS.forEach(function (ch) {
        var low = document.getElementById('lab_' + ch + '_min').value, high = document.getElementById('lab_' + ch + '_max').value;
        document.getElementById('lab_' + ch + '_value').textContent = low + ' - ' + high;
        var dual = document.getElementById('lab_' + ch + '_dual'); // shade the chosen part of the track
        dual.style.setProperty('--lo', (100 * low / 255) + '%');
        dual.style.setProperty('--hi', (100 * high / 255) + '%');
    });
}

function slider_range()
{
    var range = { min: [], max: [] };
    LAB_CHANNELS.forEach(function (ch) {
        range.min.push(document.getElementById('lab_' + ch + '_min').value);
        range.max.push(document.getElementById('lab_' + ch + '_max').value);
    });
    return range;
}

async function load_lab_colours()
{
    try {
        var response = await fetch('/lab_colours');
        show_lab_reply(await response.json());
    } catch (error) { }
    start_mask_stream();
}

//---CAMERA MASK----------------------------------------------------------------------
// A black and white silhouette of what counts as the chosen colour. It fetches one picture at a time (/maskpicture)
// rather than a video stream, so it never waits behind the camera streams for one of the browser's few connections
// to the robot. It always shows the colour chosen now, and pauses while the page is in a background tab.
var MASK_INTERVAL_MS = 150;
var mask_loop_id = 0, mask_loop_count = 0, mask_url = null; // mask_loop_id: the loop running now (0 = none)
function start_mask_stream()
{
    if (!lab_colour()) { stop_mask_stream(); return; }
    if (mask_loop_id) { return; } // already running: it picks up the new colour by itself
    mask_loop(++mask_loop_count);
}
async function mask_loop(id)
{
    mask_loop_id = id;
    while (mask_loop_id == id && robot_loaded == 1 && lab_colour()) {
        if (!document.hidden) {
            try {
                var colour = lab_colour();
                var response = await fetch('/maskpicture?colour=' + encodeURIComponent(colour) + '&t=' + Date.now());
                if (mask_loop_id != id) { break; }
                if (response.status == 200) { show_mask(await response.blob(), Number(response.headers.get('X-Match')), colour, response.headers.get('X-Swatch')); }
            } catch (error) { }
        }
        await new Promise(function (resolve) { setTimeout(resolve, MASK_INTERVAL_MS); });
    }
    if (mask_loop_id == id) { mask_loop_id = 0; }
}
function show_mask(blob, matched, colour, swatch)
{
    var img = maskframe.querySelector('img');
    if (!img) {
        maskframe.innerHTML = '<img class="videofeed" alt="Camera mask: white is what counts as the colour">';
        img = maskframe.querySelector('img');
    }
    var old = mask_url;
    mask_url = URL.createObjectURL(blob);
    img.src = mask_url;
    if (old) { URL.revokeObjectURL(old); }
    var name = colour.replace(/_/g, ' ');
    lab_match.textContent = isNaN(matched) ? '' : Math.round(matched * 100) + '% of the picture is ' + name;
    show_swatch(swatch, matched > 0 ? 'What ' + name + ' looks like to the camera now' : 'Middle of the ' + name + ' range (nothing matches now)');
}
function show_swatch(colour, title)
{
    lab_swatch.hidden = !colour;
    lab_swatch.style.background = colour || '';
    lab_swatch.title = colour ? title : '';
}
function stop_mask_stream()
{
    mask_loop_id = 0;
    maskframe.innerHTML = ' ';
    lab_match.textContent = '';
    show_swatch(null);
    if (mask_url) { URL.revokeObjectURL(mask_url); mask_url = null; }
}

// Sliders: a minimum can't pass its maximum (it pushes it along), and the change is sent once the slider stops
document.querySelectorAll('.lab-slider').forEach(function (slider) {
    slider.addEventListener('input', function () {
        var ch = LAB_CHANNELS[slider.dataset.channel];
        var low = document.getElementById('lab_' + ch + '_min'), high = document.getElementById('lab_' + ch + '_max');
        if (Number(low.value) > Number(high.value)) {
            if (slider.dataset.end == 'min') { high.value = low.value; } else { low.value = high.value; }
        }
        show_lab_values();
        clearTimeout(lab_timer);
        lab_timer = setTimeout(send_lab_sliders, LAB_SEND_DELAY_MS);
    });
});
async function send_lab_sliders()
{
    if (!lab_colour()) { return; }
    var range = slider_range();
    show_lab_reply(await post('/set_lab_colour', { name: lab_colour(), min: range.min.join(','), max: range.max.join(',') }));
}

lab_colour_select.onchange = function () { show_lab_sliders(); start_mask_stream(); lab_note_text(''); };
lab_tolerance.oninput = function () { lab_tolerance_value.textContent = lab_tolerance.value; };

// A new colour starts by matching everything: pick it from the picture next
lab_add_form.onsubmit = async function (event) {
    event.preventDefault();
    var name = lab_add_name.value.trim().toLowerCase().replace(/ /g, '_');
    if (!name) { return; }
    if (lab_colours[name]) { lab_note_text(name + ' is already a colour'); return; }
    var reply = await post('/set_lab_colour', { name: name, min: '0,0,0', max: '255,255,255' });
    if (reply.colours) {
        lab_add_name.value = '';
        show_lab_reply(reply, name);
        start_mask_stream();
        lab_note_text('Added ' + name + '. Click it in the camera picture to pick its colour, then Save.');
    } else { lab_note_text(reply.message); }
};

lab_delete_button.onclick = async function () {
    var name = lab_colour();
    if (!name || !confirm('Delete the colour ' + name + '? (It stays in the file until you press Save.)')) { return; }
    show_lab_reply(await post('/delete_lab_colour', { name: name }));
    start_mask_stream();
};

// Click to pick: the spot clicked in the camera picture (or the preview) sets the range
function pick_lab_colour(event)
{
    if (!lab_pick_switch.checked || !lab_colour() || robot_loaded != 1) { return; }
    var img = event.currentTarget.querySelector('img');
    if (!img) { return; }
    var box = img.getBoundingClientRect();
    var x = (event.clientX - box.left) / box.width, y = (event.clientY - box.top) / box.height;
    if (x < 0 || x > 1 || y < 0 || y > 1) { return; }
    post('/sample_lab_colour', { name: lab_colour(), x: x.toFixed(4), y: y.toFixed(4), tolerance: lab_tolerance.value })
        .then(function (reply) { show_lab_reply(reply); });
}
[videofeed, maskframe].forEach(function (frame) {
    frame.classList.add('lab-pick-target');
    frame.addEventListener('click', pick_lab_colour);
});
lab_pick_switch.onchange = function () {
    document.querySelectorAll('.lab-pick-target').forEach(function (frame) { frame.classList.toggle('picking', lab_pick_switch.checked); });
};
lab_pick_switch.onchange();

// Test: colour detection for just this colour (the detection buttons and Detection Data follow it)
lab_test_button.onclick = async function () {
    if (!lab_colour()) { return; }
    var reply = await post('/set_detection', { detector: 'colour', on: '1', options: lab_colour() });
    lab_note_text(reply.detectors ? 'Looking for ' + lab_colour() + ': see Detection Data.' : reply.message);
};

lab_save_button.onclick = async function () {
    lab_save_button.disabled = true;
    show_lab_reply(await post('/save_lab_colours', {}));
    lab_save_button.disabled = false;
};
lab_undo_button.onclick = async function () {
    if (!lab_unsaved.hidden && !confirm('Undo every colour change since the last Save?')) { return; }
    show_lab_reply(await post('/revert_lab_colours', {}));
    start_mask_stream();
};
lab_backup_button.onclick = async function () {
    if (!lab_backup_select.value) { return; }
    show_lab_reply(await post('/revert_lab_colours', { backup: lab_backup_select.value }));
    start_mask_stream();
};

on_robot_shown(load_lab_colours);
on_robot_hidden(function () { stop_mask_stream(); lab_unsaved.hidden = true; lab_note_text(''); });
