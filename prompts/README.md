# Prompts

The instructions the robot's language model is given. They are read again for every command, so a change here
works straight away, with no restart.

- **voice_agent.md**: what the voice agent's language model is told for every spoken (or typed) command. It answers
  with a plan: what to say, which face to show, and the commands to carry out one after another. The words in curly
  brackets are filled in each time:
  - `{name}`: the robot's name
  - `{emotions}`: the faces it can show
  - `{commands}`: every command it can use, with its settings (the built-in ones, and the robot's behaviours and
    routines)
  - `{time}`, `{status}`: the time, and what the robot is doing
  - `{camera}`: what the camera detectors that are on can see right now, so it can answer "what can you see?"
- **describe_view_picture.md**: for the describe_view command, when the camera picture goes to GPT (needs an OpenAI
  key).
- **describe_view_detections.md**: for the describe_view command without a picture: the language model only gets
  the detections.

Simple commands like "turn left" or "move forward 2 seconds" don't use a language model at all: the keyword matcher
in `interfaces/voiceagentinterface.py` does them straight away.

The code that uses these files is in `interfaces/voiceagentinterface.py` (look for `load_prompt`).
