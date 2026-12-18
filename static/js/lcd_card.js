/* The LCD Screen card on the Dashboard (templates/parts/lcd_card.html, routes/lcd.py): click a face to keep it on
   the robot's screen, Stop to clear it, or show a message over the chosen face for a few seconds. The screen can't
   be asked what it shows, so the "Showing" line is what was last sent (by this card or the voice agent).
   Needs robot_common.js. */

var lcd_chosen = 'happy'; // the face a message is shown over

function show_lcd_state(state)
{
    if (!state || state.loaded === false) { return; }
    document.querySelectorAll('.lcd-face').forEach(function (button) {
        var on = button.dataset.emotion == state.emotion;
        button.classList.toggle('active', on);
        button.setAttribute('aria-pressed', on ? 'true' : 'false');
    });
    if (state.emotion) { lcd_chosen = state.emotion; }
    var parts = [];
    if (state.emotion) {
        var button = document.querySelector('.lcd-face[data-emotion="' + state.emotion + '"]');
        parts.push((button ? button.querySelector('.lcd-emoji').textContent + ' ' : '') + state.emotion);
    }
    if (state.text) { parts.push('"' + state.text + '" (' + Math.ceil(state.text_seconds_left) + ' s left)'); }
    else if (state.emotion && state.seconds_left != null) { parts.push(Math.ceil(state.seconds_left) + ' s left'); }
    lcd_showing.textContent = 'Showing: ' + (parts.length ? parts.join(' · ') : 'nothing');
}

async function poll_lcd_status()
{
    try {
        var response = await fetch('/lcd_status');
        show_lcd_state(await response.json());
    } catch (error) { }
}

function lcd_reply(reply)
{
    if (reply.emotion !== undefined) { show_lcd_state(reply); }
    else if (reply.message) { lcd_showing.textContent = reply.message; }
}

document.querySelectorAll('.lcd-face').forEach(function (button) {
    button.onclick = async function () {
        lcd_chosen = button.dataset.emotion;
        lcd_reply(await post('/lcd_face', { emotion: button.dataset.emotion }));
    };
});

lcd_stop_button.onclick = async function () {
    lcd_reply(await post('/lcd_face', { emotion: 'stop' }));
};

lcd_message_form.onsubmit = async function (event) {
    event.preventDefault();
    var text = lcd_message_input.value.trim();
    if (!text) { lcd_message_input.focus(); return; }
    lcd_message_button.disabled = true;
    lcd_reply(await post('/lcd_message', { text: text, emotion: lcd_chosen, seconds: lcd_seconds_select.value }));
    lcd_message_button.disabled = false;
};

add_poller(poll_lcd_status, 1000);
