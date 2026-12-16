/* The Voice Agent card (Configure Robot page): listening, the transcript, typed commands, the language model
   ("Brain") and the Piper voice and speaker volume. Needs robot_common.js. */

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

on_robot_shown(function () { load_voice_settings(); load_llm_settings(); });
on_robot_hidden(function () { show_voice_status(false, 'off'); stop_mic_monitor(); });
add_poller(poll_voice_status, 1000);
