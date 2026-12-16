/* The Dashboard's own cards: movement, the SLAM map, the sensors and the voice badge in the header.
   Loading the robot, the camera and detection are in robot_common.js (loaded first). */

//---MOVEMENT-------------------------------------------------------------------------
// The movement and claw buttons are hold-down buttons (see robot_common.js). Stop is a normal click.
move_stop_button.onclick = function () { end_hold(); post('/stop', {}); };

//---SENSORS CARD---------------------------------------------------------------------
var LOW_VOLTAGE = 7.0; // volts, the chip turns red below this
sensor_hooks.push(show_sensor_data); // robot_common.js polls /sensor_data

function show_sensor_data(reply)
{
    var v = reply.voltage;
    var offline = reply.board_online === false; // the board's readings have stopped, so the voltage is an old one
    sensor_voltage.textContent = v == null ? 'no reading' : v.toFixed(2) + ' V' + (offline ? ' (old)' : '');
    sensor_voltage.className = 'data-chip' + (offline || (v != null && v < LOW_VOLTAGE) ? ' chip-low' : '');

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

on_robot_shown(function () {
    mapfeed.innerHTML = '<img src="/mapfeed?t=' + Date.now() + '" class="videofeed" alt="Live SLAM map">';
});
on_robot_hidden(function () { mapfeed.innerHTML = ' '; show_map_status('off'); });
add_poller(poll_map_status, 2000);

//---VOICE BADGE------------------------------------------------------------------------
// The Voice Agent card is on the Configure Robot page; the header badge shows what it is doing
async function poll_voice_badge()
{
    try {
        var response = await fetch('/voice_status');
        var reply = await response.json();
        if (!reply.loaded) { return; }
        var state = !reply.available ? 'unavailable' : (reply.listening ? reply.state : 'off');
        voice_badge_text.textContent = 'voice ' + state;
        voice_badge.className = 'badge text-decoration-none ' + (!reply.listening ? 'text-bg-secondary' :
            (state == 'listening' || state == 'understanding' || state == 'thinking') ? 'text-bg-success' : 'text-bg-info');
    } catch (error) { }
}
add_poller(poll_voice_badge, 2000);
on_robot_shown(function () { voice_badge.style.display = ''; });
on_robot_hidden(function () { voice_badge.style.display = 'none'; voice_badge_text.textContent = 'voice off'; });

//---START----------------------------------------------------------------------------
start_page();
