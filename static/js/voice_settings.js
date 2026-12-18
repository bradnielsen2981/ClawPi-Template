/* The Voice Agent card's settings, on the Configure Robot page only: Large Language Model (the model and its
   key), Speech to Text, Text to Speech (engine, Piper voice, test phrase) and Volume. Needs robot_common.js and voice_card.js. */

//---LANGUAGE MODEL AND SPEECH ENGINES (Large Language Model, Speech to Text, Text to Speech)---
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

//---VOICE AND VOLUME SECTIONS (in the Voice Agent card)-------------------------------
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
        if (typeof reply.min_command_level == 'number') { show_min_command(reply.min_command_level); }
        if (typeof reply.silence_seconds == 'number') { show_voice_config(silence_slider, reply.silence_seconds); }
        if (typeof reply.llm_timeout == 'number') { show_voice_config(llm_timeout_slider, reply.llm_timeout); }
        ['voice', 'sound', 'music'].forEach(function (kind) {
            var value = reply[kind + '_volume'];
            if (typeof value == 'number') { show_voice_config(document.getElementById(kind + '_volume_slider'), value); }
        });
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

// Quietest command: speech quieter than this is ignored (the red line on the Mic bar)
function show_min_command(level)
{
    min_command_slider.value = level;
    min_command_value.textContent = level;
}
var min_command_timer = null;
min_command_slider.oninput = function () {
    min_command_value.textContent = min_command_slider.value;
    clearTimeout(min_command_timer);
    min_command_timer = setTimeout(async function () {
        var reply = await post('/set_min_command_level', { level: min_command_slider.value });
        if (reply && typeof reply.min_command_level == 'number') { show_min_command(reply.min_command_level); }
    }, 150);
};

// Pause that ends a sentence and language model timeout: saved in the config table with /set_config (data-key),
// and the robot applies them to the voice agent straight away (Robot.apply_config)
function show_voice_config(slider, value)
{
    slider.value = value;
    document.getElementById(slider.id.replace('_slider', '_value')).textContent = value + slider.dataset.unit;
}
document.querySelectorAll('.voice-config-slider').forEach(function (slider) {
    var timer = null;
    slider.oninput = function () {
        show_voice_config(slider, slider.value);
        clearTimeout(timer);
        timer = setTimeout(async function () {
            var reply = await post('/set_config', { key: slider.dataset.key, value: slider.value });
            if (reply && reply.message == 'saved') { show_voice_config(slider, reply.value); }
            else if (reply) { slider.closest('details').querySelector('p[id$="_note"]').textContent = reply.message; }
        }, 150);
    };
});

on_robot_shown(function () { load_voice_settings(); load_llm_settings(); });
