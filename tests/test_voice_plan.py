# Tests for the voice agent's plans: the language model answers with what to say, a face to show and the steps to do
# in order, and a newer command replaces an older one. No microphone, speaker, robot or language model is needed:
# a fake robot and a fake language model stand in for them.
# Run: python3 tests/test_voice_plan.py
import os, sys, json, threading, time, unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'interfaces'))
import voiceagentinterface as voice
from voiceagentinterface import VoiceAgentInterface, parse_plan, load_prompt


class FakeCamera():
    def __init__(self):
        self.detectors = ['detect_object']
        self.data = {'detect_object': {'targets': [{'class': 'cup', 'score': 0.9, 'rect': [20, 200, 80, 80],
                                                    'distance': 450}]}}

    def get_detectors(self):
        return list(self.detectors)

    def get_detection_data(self):
        return self.data

    def get_rgb_frame(self):
        return None


class FakeRobot():
    """Records what it is asked to do. A move takes its full time unless interrupt_spoken() cuts it short."""
    def __init__(self, seconds_per_move=0.6):
        self.CAMERA = FakeCamera()
        self.override_count = 0
        self.seconds_per_move = seconds_per_move
        self.done = []          # finished moves and turns, in order
        self.emotions = []
        self.interrupts = 0
        self._cut = threading.Event()

    def _drive(self, what):
        self._cut.clear()
        if self._cut.wait(self.seconds_per_move):
            self.done.append(what + ' (cut short)')
        else:
            self.done.append(what)

    def move_forward(self, seconds, direction='forward'):
        self._drive(f"move {direction}")

    def move_sideways(self, seconds, direction='left'):
        self._drive(f"move {direction}")

    def rotate_degrees(self, degrees):
        self._drive(f"turn {degrees:g}")

    def interrupt_spoken(self, stop_wheels=True):
        self.interrupts += 1
        self._cut.set()

    def override_voice(self):
        self.override_count += 1
        self.interrupt_spoken()

    def stop_task(self):
        pass

    def show_emotion(self, emotion):
        self.emotions.append(emotion)

    def get_battery_voltage(self):
        return 7.9


class FakeLLM():
    """Stands in for an OpenAI-style client. answers: user text -> (seconds to think, plan dict or raw text)."""
    def __init__(self, answers):
        self.answers = answers
        self.timeout = 5
        self.requests = []
        self.chat = SimpleNamespace(completions=SimpleNamespace(create=self._create))

    def _create(self, **request):
        self.requests.append(request)
        text = request['messages'][-1]['content']
        delay, answer = self.answers[text]
        time.sleep(delay)
        content = answer if isinstance(answer, str) else json.dumps(answer)
        return SimpleNamespace(model='fake', choices=[SimpleNamespace(message=SimpleNamespace(content=content))])


def make_agent(robot, llm):
    agent = VoiceAgentInterface(robot=robot)
    agent.settings['provider'] = 'openrouter'
    agent.settings['keys'] = {}  # no OpenAI key: describe_view isn't offered
    agent._chat_client = lambda: (llm, 'fake')
    agent.speaker_on = False
    return agent


def ask(agent, text):
    """Runs a command in the background, like the listening thread does. Returns (thread, {'reply'})."""
    result = {}
    thread = threading.Thread(target=lambda: result.update(reply=agent.process_text(text, speak=False)), daemon=True)
    thread.start()
    return thread, result


THERE_AND_BACK = "move forward for three seconds, turn around and come back"
THERE_AND_BACK_PLAN = {'reply': "Okay, there and back.", 'emotion': 'happy',
                       'steps': [{'command': 'move', 'arguments': {'direction': 'forward', 'seconds': 3}},
                                 {'command': 'turn', 'arguments': {'degrees': 180}},
                                 {'command': 'move', 'arguments': {'direction': 'forward', 'seconds': 3}}]}


class TestPlans(unittest.TestCase):

    def test_steps_are_done_in_order_with_the_face(self):
        robot = FakeRobot(seconds_per_move=0.05)
        llm = FakeLLM({THERE_AND_BACK: (0, THERE_AND_BACK_PLAN)})
        agent = make_agent(robot, llm)
        reply = agent.process_text(THERE_AND_BACK, speak=False)
        self.assertEqual(robot.done, ['move forward', 'turn 180', 'move forward'])
        self.assertEqual(robot.emotions, ['happy'])
        self.assertEqual(reply, "Okay, there and back.")
        self.assertEqual(len(llm.requests), 1)  # one request for the whole plan

    def test_simple_command_skips_the_language_model(self):
        robot = FakeRobot(seconds_per_move=0.05)
        llm = FakeLLM({})
        agent = make_agent(robot, llm)
        agent.process_text("turn left 90 degrees", speak=False)
        self.assertEqual(robot.done, ['turn 90'])
        self.assertEqual(llm.requests, [])

    def test_the_prompt_comes_from_the_prompts_folder_with_the_camera_and_commands(self):
        robot = FakeRobot()
        llm = FakeLLM({"what can you see?": (0, {'reply': "A cup on the left.", 'emotion': 'happy', 'steps': []})})
        agent = make_agent(robot, llm)
        self.assertEqual(agent.process_text("what can you see?", speak=False), "A cup on the left.")
        system = llm.requests[0]['messages'][0]['content']
        self.assertIn(f"You are {agent.name}", system)
        self.assertIn('"class":"cup"', system)       # the detection data, as JSON for OpenRouter
        self.assertIn('- turn(degrees: number)', system)
        self.assertNotIn('- describe_view', system)  # without an OpenAI key the detections are all it could use
        self.assertNotIn('{camera}', system)
        self.assertEqual(robot.done, [])

    def test_no_detectors_on_is_said_in_the_prompt(self):
        robot = FakeRobot()
        robot.CAMERA.detectors = []
        agent = make_agent(robot, FakeLLM({}))
        self.assertIn("None of your camera detectors are on", agent._voice_prompt())

    def test_answers_from_commands_are_said_after_the_reply(self):
        robot = FakeRobot()
        llm = FakeLLM({"how is your battery": (0, {'reply': "Let me check.", 'emotion': None,
                                                   'steps': [{'command': 'battery'}]})})
        agent = make_agent(robot, llm)
        self.assertEqual(agent.process_text("how is your battery", speak=False),
                         "Let me check. My battery is at 7.9 volts.")

    def test_made_up_settings_and_faces_are_ignored(self):
        robot = FakeRobot(seconds_per_move=0.05)
        llm = FakeLLM({"spin round": (0, {'reply': "Spinning.", 'emotion': 'ecstatic',
                                          'steps': [{'command': 'turn', 'arguments': {'degrees': 360, 'speed': 9}}]})})
        agent = make_agent(robot, llm)
        agent.process_text("spin round", speak=False)
        self.assertEqual(robot.done, ['turn 360'])
        self.assertEqual(robot.emotions, [])

    def test_an_answer_that_isnt_a_plan_falls_back_to_keywords(self):
        robot = FakeRobot()
        llm = FakeLLM({"tell me a joke please": (0, "Why did the robot cross the road?")})
        agent = make_agent(robot, llm)
        self.assertEqual(agent.process_text("tell me a joke please", speak=False), "Why did the robot cross the road?")

    def test_parse_plan(self):
        plan = parse_plan('<think>hmm</think>```json\n{"reply": "Hi *there*", "emotion": "none", '
                          '"steps": [{"command": "turn", "arguments": {"degrees": 180}}, "stop"]}\n```')
        self.assertEqual(plan, {'reply': 'Hi there', 'emotion': None, 'steps': [('turn', {'degrees': 180}), ('stop', {})]})
        with self.assertRaises(ValueError):
            parse_plan("no plan here")

    def test_load_prompt_fills_in_only_its_words(self):
        text = load_prompt(voice.VOICE_PROMPT, name='Robo')
        self.assertIn('You are Robo', text)
        self.assertIn('{"reply":', text)  # the JSON example is left alone


class TestNewerCommands(unittest.TestCase):

    def test_newer_command_replaces_one_still_waiting_for_the_language_model(self):
        robot = FakeRobot(seconds_per_move=0.05)
        llm = FakeLLM({THERE_AND_BACK: (1.0, THERE_AND_BACK_PLAN),
                       "actually just turn a little": (0, {'reply': "Okay.", 'emotion': 'playful',
                                                       'steps': [{'command': 'turn', 'arguments': {'degrees': 30}}]})})
        agent = make_agent(robot, llm)
        first, first_result = ask(agent, THERE_AND_BACK)
        time.sleep(0.3)
        second, _ = ask(agent, "actually just turn a little")
        first.join(5)
        second.join(5)
        self.assertEqual(first_result['reply'], "Skipped, because a newer command arrived.")
        self.assertEqual(robot.done, ['turn 30'])  # nothing from the first plan was done

    def test_newer_action_cuts_short_the_older_steps(self):
        robot = FakeRobot(seconds_per_move=1.0)
        llm = FakeLLM({THERE_AND_BACK: (0, THERE_AND_BACK_PLAN),
                       "no, turn right instead": (0, {'reply': "Turning right.", 'emotion': None,
                                                      'steps': [{'command': 'turn', 'arguments': {'degrees': -90}}]})})
        agent = make_agent(robot, llm)
        first, _ = ask(agent, THERE_AND_BACK)
        time.sleep(0.3)  # the first move is under way
        second, _ = ask(agent, "no, turn right instead")
        first.join(5)
        second.join(5)
        self.assertEqual(robot.done, ['move forward (cut short)', 'turn -90'])
        self.assertEqual(robot.interrupts, 1)

    def test_a_question_lets_the_older_steps_carry_on(self):
        robot = FakeRobot(seconds_per_move=0.4)
        llm = FakeLLM({THERE_AND_BACK: (0, THERE_AND_BACK_PLAN),
                       "what's your battery like": (0, {'reply': "Checking.", 'emotion': None,
                                                        'steps': [{'command': 'battery'}]})})
        agent = make_agent(robot, llm)
        first, _ = ask(agent, THERE_AND_BACK)
        time.sleep(0.2)
        started = time.monotonic()
        second, second_result = ask(agent, "what's your battery like")
        second.join(5)
        answered = time.monotonic() - started
        first.join(5)
        self.assertEqual(robot.done, ['move forward', 'turn 180', 'move forward'])
        self.assertEqual(robot.interrupts, 0)
        self.assertLess(answered, 0.5)  # answered straight away, not after the steps
        self.assertIn("7.9 volts", second_result['reply'])

    def test_stop_drops_the_rest(self):
        robot = FakeRobot(seconds_per_move=0.5)
        llm = FakeLLM({THERE_AND_BACK: (0, THERE_AND_BACK_PLAN)})
        agent = make_agent(robot, llm)
        first, first_result = ask(agent, THERE_AND_BACK)
        time.sleep(0.2)
        agent.process_text("stop", speak=False)
        first.join(5)
        self.assertEqual(robot.done, ['move forward (cut short)'])
        self.assertIn("you took over", first_result['reply'])


if __name__ == '__main__':
    unittest.main()
