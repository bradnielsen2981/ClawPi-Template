/* The Picture and Framerate Settings card (Configure Robot page). Needs robot_common.js. */

//---PICTURE AND FRAME RATE CARD (Configure Robot page)--------------------------------
// Auto exposure is as bright as it can be above the minimum frame rate; a short fixed exposure with gamma turned
// up is fastest. The settings are saved in the config table (camera.*), so they come back next time the robot starts.
var picture_sliders = [exposure_slider, min_fps_slider, gamma_slider, brightness_slider];
var auto_exposure_ms = null; // the exposure auto exposure chose, last time the settings were read
function show_camera_settings(s)
{
    if (!s) { picture_note.textContent = "The camera settings can't be read."; return; }
    auto_exposure_switch.checked = s.auto_exposure;
    exposure_slider.value = s.exposure_ms;
    auto_exposure_ms = s.auto_exposure ? s.exposure_ms : null;
    if (s.min_fps != null) { min_fps_slider.value = s.min_fps; }
    min_fps_slider.disabled = !s.auto_exposure;
    gamma_slider.value = s.gamma;
    brightness_slider.value = s.brightness;
    exposure_slider.disabled = s.auto_exposure; // auto exposure chooses it (CameraInterface._auto_exposure_loop)
    show_slider_values();
    picture_note.textContent = '';
}
function show_slider_values()
{
    exposure_value.textContent = !auto_exposure_switch.checked ? exposure_slider.value + ' ms' :
        auto_exposure_ms == null ? 'auto' : 'auto (' + auto_exposure_ms + ' ms now)';
    min_fps_value.textContent = min_fps_slider.value + ' fps';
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
