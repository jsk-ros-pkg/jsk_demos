#!/usr/bin/env python3
"""Voice chat for the G1 with a conversation loop and information gathering.

  sub  /speech_to_text      speech_recognition_msgs/SpeechRecognitionCandidates
  act  /robotsound_jp       sound_play_msgs/SoundRequest (client; SAY + PLAY_ONCE, the default
                            `speech_mode:=action`; voicevox `output_type:=audio` serves it)
  pub  /robotsound_jp/text  std_msgs/String   (`speech_mode:=topic`: fire-and-forget speech)
  pub  ~/gather_result      std_msgs/String   JSON when a gather conversation ends
  srv  ~/start_gather       std_srvs/Trigger  (re)start the gather in `gather_file`
  srv  ~/stop_gather        std_srvs/Trigger
  srv  ~/reset              std_srvs/Trigger  clear the history
  sub  ~image_topic         sensor_msgs/CompressedImage (default
                            /head_camera/d435/color/image_raw/compressed); the latest frame is
                            sent to Gemini while working on a gather item with `image: true`
  act  /g1_animation/animate  g1_animation_interfaces/Animate (client, called by Gemini
                            function calling: play_animation; see animation.py)
  pub  /right|left/eye_display/eye_status  std_msgs/String (eye_display expression, set by
                            Gemini function calling: set_eye_expression; see eyes.py)

Chat: heard text -> Gemini -> reply on /robotsound_jp, one turn at a time.
Things said while the robot is thinking are merged into the next turn, and
input is ignored while the robot speaks (its own voice reaches the mic).

Gather (see gather.py): items to find out in a natural conversation. Before
each reply an extraction call updates the status of every item, and the
reply prompt is steered toward the next missing one. When all required
items are known the robot says the closing words and ~/gather_result is
published. If the user is silent for `nudge_sec` the robot speaks again.

Console mode (`ros2 run g1_chat chat_cli`, or -p console:=true): type the user's
lines on the keyboard, replies are printed (and still spoken unless -p speak:=false).
Use `ros2 run`, not `ros2 launch`, since launch does not forward stdin.

Needs `pip install google-genai python-dotenv jsonschema` and GEMINI_API_KEY
(environment variable, or a .env file given by the `env_file` parameter).
"""

import json
import os
import queue
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from sound_play_msgs.action import SoundRequest as SoundRequestAction
from sound_play_msgs.msg import SoundRequest
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from .animation import ANIMATION_PROMPT, NAMES, Animator
from .eyes import DEFAULT_NAMES as EYE_NAMES, DEFAULT_TOPICS as EYE_TOPICS, Eyes
from .gather import EXTRACT_SYSTEM, GatherSession

SYSTEM_PROMPT = (
    "日本語で親しみやすく簡潔に話します。"
    "返答は音声で読み上げられるので、1〜2文の短い話し言葉にし、記号や絵文字、箇条書きは使わないでください。"
    "ユーザーの発話は音声認識の結果なので誤認識を含むことがあります。意図が不明なら短く聞き返してください。"
)


def load_api_key(env_file):
    key = os.environ.get("GEMINI_API_KEY")
    if not key and env_file and os.path.exists(env_file):
        from dotenv import dotenv_values

        key = dotenv_values(env_file).get("GEMINI_API_KEY")
    if not key:
        raise RuntimeError("GEMINI_API_KEY is not set (environment or env_file)")
    return key


def history_text(history, limit=60):
    """Readable transcript for the extraction call."""
    lines = []
    for c in history[-limit:]:
        text = "".join(p.text or "" for p in c.parts or [])
        if text:
            lines.append(f"{'user' if c.role == 'user' else 'robot'}: {text}")
    return "\n".join(lines)


class ChatNode(Node):
    def __init__(self, console=False):
        super().__init__("chat")
        d = self.declare_parameter
        self.model = d("model", "gemini-3.5-flash-lite").value
        self.system_prompt = d("system_prompt", SYSTEM_PROMPT).value
        env_file = d("env_file", ".env").value
        self.max_history = d("max_history", 20).value  # messages
        self.sec_per_char = d("sec_per_char", 0.25).value
        self.speech_margin = d("speech_margin", 1.5).value
        self.min_confidence = d("min_confidence", 0.0).value
        self.gather_file = d("gather_file", "").value
        self.autostart = d("gather_autostart", True).value
        self.nudge_override = d("nudge_sec", -1.0).value  # <0: use the yaml value
        self.console = d("console", console).value  # keyboard in, text out
        self.speak = d("speak", not console).value  # speak the replies
        # "action": SoundRequest action on `speech_action` (waits for the speech to end);
        # "topic": publish std_msgs/String on /robotsound_jp/text
        self.speech_mode = d("speech_mode", "action").value
        speech_action = d("speech_action", "/robotsound_jp").value
        self.speaker = d("speaker", "").value  # voicevox speaker (arg2); "" = server default
        if self.speech_mode not in ("action", "topic"):
            raise ValueError(f"speech_mode must be action or topic, got {self.speech_mode!r}")
        # camera image for gather items with `image: true` ("" = disabled)
        image_topic = d("image_topic", "/head_camera/d435/color/image_raw/compressed").value
        self.image_max_age = d("image_max_age", 3.0).value  # s; older frames are not used
        # let Gemini call play_animation (g1_animation action server)
        use_animation = d("animation", True).value
        animation_action = d("animation_action", "/g1_animation/animate").value
        # let Gemini call set_eye_expression (eye_display eye_status topics)
        use_eyes = d("eyes", True).value
        eye_names = d("eye_names", EYE_NAMES).value  # = names: of the eye_asset_file
        eye_topics = d("eye_topics", EYE_TOPICS).value
        # speech input: "speech_to_text" (SpeechRecognitionCandidates on /speech_to_text),
        # "final" (std_msgs/String on speech/final) or "partial" (speech/partial, from stt.py)
        self.speech_source = d("speech_source", "speech_to_text").value
        if self.speech_source not in ("speech_to_text", "final", "partial"):
            raise ValueError(
                "speech_source must be speech_to_text, final or partial, "
                f"got {self.speech_source!r}"
            )

        from google import genai

        self.client = genai.Client(api_key=load_api_key(env_file))
        self.animator = None
        if use_animation and NAMES:
            self.animator = Animator(self, animation_action)
        elif use_animation:
            self.get_logger().warn("g1_animation not found: replies come without gestures")
        self.eyes = Eyes(self, eye_names, eye_topics) if use_eyes else None
        self.history = []
        self.mute_until = 0.0
        self.last_activity = time.monotonic()
        self.gather = None  # GatherSession; touched by the worker thread only
        self.gather_cfg = {}
        self.gather_start = 0.0
        self.queue = (
            queue.Queue()
        )  # (kind, text): utterance | event | start | stop | reset

        cb = ReentrantCallbackGroup()
        self.pub = self.create_publisher(String, "/robotsound_jp/text", 10)
        self.speech_client = ActionClient(self, SoundRequestAction, speech_action)
        self.speech_done = threading.Event()  # set while no speech goal is active
        self.speech_done.set()
        self.last_image = None  # (monotonic time, jpeg/png bytes, mime type)
        if image_topic:
            from sensor_msgs.msg import CompressedImage

            self.create_subscription(
                CompressedImage, image_topic, self.on_image, 1, callback_group=cb
            )
        self.pub_result = self.create_publisher(String, "~/gather_result", 10)
        if self.console:
            self.speech_topic = None  # console mode needs no mic / speech input
        elif self.speech_source == "speech_to_text":
            self.speech_topic = "/speech_to_text"
            try:
                from speech_recognition_msgs.msg import SpeechRecognitionCandidates
            except ImportError as e:
                raise RuntimeError(
                    "speech_recognition_msgs not found: build jsk_3rdparty "
                    "(ros_speech_recognition) and source it, use `-p speech_source:=final` "
                    "with stt.py, or use `ros2 run g1_chat chat_cli`"
                ) from e

            self.create_subscription(
                SpeechRecognitionCandidates,
                self.speech_topic,
                self.on_speech,
                10,
                callback_group=cb,
            )
        else:
            self.speech_topic = "speech/" + self.speech_source
            self.create_subscription(
                String,
                self.speech_topic,
                self.on_text,
                10,
                callback_group=cb,
            )
        for name, kind in (
            ("start_gather", "start"),
            ("stop_gather", "stop"),
            ("reset", "reset"),
        ):
            self.create_service(
                Trigger, "~/" + name, self._trigger(kind), callback_group=cb
            )
        threading.Thread(target=self.worker, daemon=True).start()
        if self.console:
            threading.Thread(target=self.read_keyboard, daemon=True).start()
        if self.gather_file and self.autostart:
            self.queue.put(("start", ""))
        self.get_logger().info(
            "chat ready" + ("" if self.console else f": listening on {self.speech_topic}")
        )

    # ------------------------------------------------------------ ROS side
    def _trigger(self, kind):
        def handler(_req, res):
            if kind == "start" and not self.gather_file:
                res.success, res.message = False, "gather_file parameter is not set"
            else:
                self.queue.put((kind, ""))
                res.success, res.message = True, kind
            return res

        return handler

    def on_image(self, msg):
        fmt = msg.format.lower()
        mime = "image/png" if "png" in fmt else "image/jpeg"
        self.last_image = (time.monotonic(), bytes(msg.data), mime)

    def image_part(self):
        """Latest camera frame as a Gemini Part, or None if missing / too old."""
        from google.genai import types

        img = self.last_image
        if img is None or time.monotonic() - img[0] > self.image_max_age:
            self.get_logger().warn("no recent camera image: asking without it")
            return None
        return types.Part.from_bytes(data=img[1], mime_type=img[2])

    def with_image(self, contents, part):
        """contents with `part` added to the last user turn (history stays image-free)."""
        if part is None or not contents:
            return contents
        from google.genai import types

        last = contents[-1]
        return contents[:-1] + [
            types.Content(role=last.role, parts=list(last.parts) + [part])
        ]

    def on_speech(self, msg):
        if not msg.transcript:
            return
        conf = msg.confidence[0] if msg.confidence else 1.0
        if conf >= self.min_confidence:
            self.on_text(msg.transcript[0])

    def on_text(self, msg):
        text = (msg if isinstance(msg, str) else msg.data).strip()
        if not text or time.monotonic() < self.mute_until:
            return
        self.last_activity = time.monotonic()
        self.get_logger().info(f"heard: {text}")
        self.queue.put(("utterance", text))

    def read_keyboard(self):
        print(
            "console mode: type a line and press Enter (/reset, /start, /stop, /quit)",
            flush=True,
        )
        while rclpy.ok():
            try:
                line = input("you> ").strip()
            except EOFError:
                break
            if line in ("/quit", "/exit"):
                rclpy.try_shutdown()
                break
            cmd = {"/reset": "reset", "/start": "start", "/stop": "stop"}.get(line)
            if cmd == "start" and not self.gather_file:
                print("gather_file is not set", flush=True)
            elif cmd:
                self.queue.put((cmd, ""))
            elif line:
                self.last_activity = time.monotonic()
                self.queue.put(("utterance", line))

    def say(self, text):
        if self.console:
            print(f"\rrobot> {text}\nyou> ", end="", flush=True)
        else:
            self.get_logger().info(f"say: {text}")
        if self.speak:
            self.mute_until = (
                time.monotonic() + len(text) * self.sec_per_char + self.speech_margin
            )
            if self.speech_mode == "action":
                self.say_action(text)
            else:
                self.pub.publish(String(data=text))
        else:
            self.mute_until = time.monotonic()

    def say_action(self, text):
        """Send the text as a SoundRequest goal without blocking the caller.

        The server takes one goal at a time, so wait for the previous one first.
        While it runs the microphone stays muted; when the result arrives only
        `speech_margin` of audio still buffered downstream is waited for.
        """
        if not self.speech_done.wait(30.0):
            self.get_logger().warn("previous speech did not finish in 30 s")
        if not self.speech_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error("speech action server is not running: not spoken")
            self.mute_until = time.monotonic()
            return
        goal = SoundRequestAction.Goal()
        goal.sound_request = SoundRequest(
            sound=SoundRequest.SAY,
            command=SoundRequest.PLAY_ONCE,
            volume=1.0,
            arg=text,
            arg2=self.speaker,
        )
        self.speech_done.clear()

        def finished(future=None, error=None):
            if error:
                self.get_logger().error(f"speech failed: {error}")
            self.mute_until = time.monotonic() + self.speech_margin
            self.speech_done.set()

        def on_result(future):
            try:
                status = future.result().status
                finished(error=None if status == 4 else f"status {status}")  # 4: SUCCEEDED
            except Exception as e:
                finished(error=e)

        def on_goal(future):
            try:
                handle = future.result()
            except Exception as e:
                finished(error=e)
                return
            if not handle.accepted:
                finished(error="goal rejected (the server is busy or not SAY + PLAY_ONCE)")
                return
            handle.get_result_async().add_done_callback(on_result)

        self.speech_client.send_goal_async(goal).add_done_callback(on_goal)

    # ------------------------------------------------------------ worker
    def worker(self):
        while rclpy.ok():
            try:
                items = [self.queue.get(timeout=0.2)]
            except queue.Empty:
                self.idle_checks()
                continue
            while True:  # merge what was said meanwhile
                try:
                    items.append(self.queue.get_nowait())
                except queue.Empty:
                    break
            try:
                self.handle_items(items)
            except Exception as e:  # network / API errors must not kill the node
                self.get_logger().error(f"turn failed: {type(e).__name__}: {e}")

    def handle_items(self, items):
        said, events = [], []
        for kind, text in items:
            if kind == "utterance":
                said.append(text)
            elif kind == "event":
                events.append(text)
            elif kind == "start":
                self.start_gather()
                events.append(
                    "会話を始めてください。"
                    + self.gather_cfg.get("opening_instruction", "")
                )
                if not self.gather_cfg.get("robot_starts", False):
                    events.pop()
            elif kind == "stop":
                self.finish_gather("stopped")
            elif kind == "reset":
                self.history.clear()
        if said:
            self.turn(" ".join(said), internal=False)
        elif events:
            self.turn(" ".join(events), internal=True)

    def idle_checks(self):
        g = self.gather
        if g is None:
            return
        cfg, now = self.gather_cfg, time.monotonic()
        if (
            cfg.get("timeout_sec", 0) > 0
            and now - self.gather_start > cfg["timeout_sec"]
        ):
            self.finish_gather("timeout")
        elif cfg.get("max_turns", 0) > 0 and g.user_turns >= cfg["max_turns"]:
            self.finish_gather("max_turns reached")
        else:
            quiet = now - max(self.last_activity, self.mute_until)
            nudge = cfg.get("nudge_sec", 0)
            if nudge > 0 and quiet > nudge:
                self.last_activity = now
                self.get_logger().info(f"nudge after {quiet:.0f} s of silence")
                self.queue.put(
                    (
                        "event",
                        f"お客様が{quiet:.0f}秒ほど黙っています。"
                        "状況に合わせて自然に声をかけてください。",
                    )
                )

    # ------------------------------------------------------------ dialogue
    def system(self):
        parts = [self.system_prompt]
        if self.animator is not None:
            parts.append(ANIMATION_PROMPT)
        if self.eyes is not None:
            parts.append(self.eyes.prompt)
        if self.gather is not None:
            parts.append(self.gather.prompt_section())
        return "\n\n".join(parts)

    def turn(self, text, internal):
        from google.genai import types

        user = f"[状況: {text}]" if internal else text
        self.history.append(types.Content(role="user", parts=[types.Part(text=user)]))
        session = self.gather
        closing = False
        image = None
        if session is not None:
            if not internal:
                session.note_user_turn()
                self.extract(session)
            closing = session.complete()
            if session.wants_image():
                image = self.image_part()
        # callables are executed by the SDK (automatic function calling) and the
        # model then continues with its spoken reply
        tools = [t.tool for t in (self.animator, self.eyes) if t is not None] or None
        res = self.client.models.generate_content(
            model=self.model,
            contents=self.with_image(self.history, image),
            config=types.GenerateContentConfig(
                system_instruction=self.system(), tools=tools
            ),
        )
        reply = (res.text or "").strip()
        if reply:
            self.history.append(
                types.Content(role="model", parts=[types.Part(text=reply)])
            )
            self.say(reply)
        else:
            self.history.pop()
        del self.history[: -self.max_history]
        while self.history and self.history[0].role != "user":  # start on a user turn
            self.history.pop(0)
        if closing and reply:
            self.finish_gather("ok")

    # ------------------------------------------------------------ gather
    def start_gather(self):
        with open(self.gather_file) as f:
            cfg = yaml.safe_load(f) or {}
        self.gather = GatherSession(
            cfg["items"], cfg.get("context", ""), cfg.get("closing_instruction", "")
        )
        self.gather_cfg = cfg
        if self.nudge_override >= 0:
            cfg["nudge_sec"] = self.nudge_override
        self.gather_start = self.last_activity = time.monotonic()
        self.get_logger().info(f"gather: {[it['name'] for it in self.gather.items]}")

    def finish_gather(self, message):
        s = self.gather
        if s is None:
            return
        self.gather = None
        result = {
            "success": message == "ok",
            "message": message,
            "turns": s.user_turns,
            "answers": s.answers(),
            "status": s.status,
        }
        self.get_logger().info(
            f"gather finished ({message}): "
            f"{json.dumps(s.answers(), ensure_ascii=False)}"
        )
        self.pub_result.publish(String(data=json.dumps(result, ensure_ascii=False)))

    def extract(self, session):
        from google.genai import types

        cfg = types.GenerateContentConfig(
            system_instruction=EXTRACT_SYSTEM,
            response_mime_type="application/json",
            response_json_schema=session.extraction_schema(),
        )
        contents = [
            types.Content(
                role="user",
                parts=[
                    types.Part(
                        text=session.extraction_prompt(history_text(self.history))
                    )
                ],
            )
        ]
        if session.wants_image():
            contents = self.with_image(contents, self.image_part())
        try:
            r = self.client.models.generate_content(
                model=self.model, config=cfg, contents=contents
            )
            out = json.loads(r.text)
        except Exception as e:
            self.get_logger().error(
                f"gather extraction failed: {type(e).__name__}: {e}"
            )
            return
        for name in session.update(out):
            st = session.status[name]
            self.get_logger().info(
                f"gather: {name} -> {st['status']}"
                + (
                    f" {json.dumps(st['value'], ensure_ascii=False)}"
                    if "value" in st
                    else ""
                )
            )


def cli(args=None):
    """Console mode: keyboard in, text out (replies are not spoken)."""
    main(args, console=True)


def main(args=None, console=False):
    rclpy.init(args=args)
    node = ChatNode(console)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    try:
        node.destroy_node()
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
