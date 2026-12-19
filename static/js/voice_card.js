/* The Voice Agent card (Dashboard and Configure Robot page): listening and the voice on and off, the microphone,
   the transcript and typed commands. Its settings (Configure Robot page only) are in voice_settings.js.
   Needs robot_common.js. */

//---VOICE AGENT CARD-----------------------------------------------------------------
// The button turns listening on and off. Everything heard appears in the box as soon as it is understood,
// with the robot's reply added underneath once it is ready.
var MIC_BAR_FULL = 1500; // loudness that fills the Mic bar: normal speech near the robot is ~600-1000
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

// The Voice button turns the robot's voice and sounds on and off (both start off when the robot loads)
var speaker_on = false, speaker_busy = false;
function show_speaker(on)
{
    speaker_on = on;
    var label = on ? "Turn the robot's voice and sounds off" : "Turn the robot's voice and sounds on";
    speaker_toggle_button.innerHTML = '<i class="fa-solid ' + (on ? 'fa-volume-high' : 'fa-volume-xmark') +
                                      '" aria-hidden="true"></i> ' + (on ? 'Voice on' : 'Voice off');
    speaker_toggle_button.className = 'btn ' + (on ? 'btn-outline-primary' : 'btn-outline-secondary');
    speaker_toggle_button.setAttribute('aria-pressed', on ? 'true' : 'false');
    speaker_toggle_button.setAttribute('aria-label', on ? 'Turn the voice off' : 'Turn the voice on');
    speaker_toggle_button.title = label;
}
speaker_toggle_button.onclick = async function () {
    if (robot_loaded != 1 || speaker_busy) { return; }
    speaker_busy = true;
    speaker_toggle_button.disabled = true;
    var reply = await post('/set_speaker', { on: !speaker_on });
    speaker_busy = false;
    speaker_toggle_button.disabled = false;
    if (reply && typeof reply.speaker_on == 'boolean') { show_speaker(reply.speaker_on); }
};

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
    var reply = await post('/type_command', { text: text, speak: true }); // only heard if the voice is on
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

//---PROGRESS BAR--------------------------------------------------------------------
// One part for each stage of the voice agent. The one working is lit and moving, finished ones are green with the
// time they took, one that failed is red, and one that wasn't needed (e.g. no language model for "stop") is faded.
function show_voice_progress(progress, listening)
{
    var stage = progress ? progress.stage : null, done = stage == 'done', times = (progress && progress.times) || {};
    var recording = !!(progress && progress.recording);
    document.querySelectorAll('.voice-stage').forEach(function (part) {
        var name = part.dataset.stage, look = '', time = '';
        if (name in times) { look = 'done'; time = times[name].toFixed(1) + ' s'; }
        if (name == stage) {
            look = 'active';
            time = Math.round((times[name] || 0) + progress.seconds) + ' s' + (progress.limit ? ' (max ' + progress.limit + ')' : '');
        } else if (stage && progress.failed.indexOf(name) >= 0) { look = 'failed'; }
        else if (done && !look) { look = 'skipped'; time = 'not needed'; }
        if (name == 'hear' && recording) { look = 'active'; time = ''; }
        part.className = 'voice-stage ' + look;
        part.querySelector('.voice-stage-time').textContent = time;
        if (look == 'active') { part.setAttribute('aria-current', 'step'); } else { part.removeAttribute('aria-current'); }
    });
    var text = stage ? progress.detail : '';
    if (recording && (!stage || done)) { text = 'Hearing you'; }
    else if (!stage) { text = listening ? 'Ready: say a command' : 'Ready'; }
    if (voice_progress_text.textContent != text) { voice_progress_text.textContent = text; } // (read out when it changes)
}

// The card is checked every second, or more often while listening or working, so short stages are seen
var VOICE_FAST_MS = 400, voice_fast_timer = null;
function poll_voice_soon(reply)
{
    clearTimeout(voice_fast_timer);
    var stage = reply.progress && reply.progress.stage;
    if (robot_loaded == 1 && !document.hidden && (reply.listening || (stage && stage != 'done'))) {
        voice_fast_timer = setTimeout(poll_voice_status, VOICE_FAST_MS);
    }
}

async function poll_voice_status(with_backends)
{
    if (voice_busy) { return; } // a change is being sent
    try {
        var response = await fetch('/voice_status' + (with_backends === true ? '?backends=1' : ''));
        var reply = await response.json();
        if (!reply.loaded) { return; }
        if (!reply.available) {
            show_voice_status(false, 'unavailable');
            voice_toggle_button.disabled = speaker_toggle_button.disabled = true;
            return;
        }
        show_voice_status(reply.listening, reply.state);
        show_voice_progress(reply.progress, reply.listening);
        poll_voice_soon(reply);
        if (!speaker_busy) { show_speaker(!!reply.speaker_on); }
        if (!mic_monitor) { voice_level.style.width = (reply.listening ? Math.min(100, 100 * reply.sound_level / MIC_BAR_FULL) : 0) + '%'; }
        // The red line: speech quieter than this is ignored (the voice agent's min_command_level)
        voice_threshold.style.display = reply.min_command_level ? 'block' : 'none';
        voice_threshold.style.left = Math.min(100, 100 * (reply.min_command_level || 0) / MIC_BAR_FULL) + '%';
        show_voice_transcript(reply.transcript);
        if (reply.backends) {
            var b = reply.backends;
            if (b.speech_to_text == 'none') {
                voice_backends.textContent = "No speech to text available (install Moonshine or Vosk): only the wake word will be heard.";
            } else {
                voice_backends.replaceChildren();
                [['Speech-to-Text', b.speech_to_text], ['Large Language Model', b.understanding], ['Text-to-Speech', b.voice]].forEach(function (row) {
                    var line = document.createElement('span'), label = document.createElement('span');
                    line.className = 'voice-backend';
                    label.className = 'voice-backend-label';
                    label.textContent = row[0] + ':';
                    line.append(label, ' ' + row[1]);
                    voice_backends.append(line);
                });
            }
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
    voice_level.style.width = Math.min(100, 100 * Math.sqrt(sum / samples.length) / MIC_BAR_FULL) + '%';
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

on_robot_hidden(function () { clearTimeout(voice_fast_timer); show_voice_progress(null, false); show_voice_status(false, 'off'); show_speaker(false); stop_mic_monitor(); });
add_poller(poll_voice_status, 1000);
