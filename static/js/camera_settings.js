/* The Picture and Frame Rate card (Configure Robot page). Needs robot_common.js. */

//---PICTURE AND FRAME RATE CARD (Configure Robot page)--------------------------------
// Auto exposure is bright but slow indoors; a short exposure with gamma turned up is fast. The settings are saved
// in the config table (camera.*), so they come back next time the robot starts.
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

on_robot_shown(load_camera_settings);
