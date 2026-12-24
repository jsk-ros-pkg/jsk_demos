"""Gemini function calling -> eye_display (round LCD eyes).

`Eyes.set_eye_expression` is handed to Gemini as a tool. It publishes the
expression name (std_msgs/String) on every topic in `topics`, by default
/right/eye_display/eye_status and /left/eye_display/eye_status, which the
eye_display micro-ROS firmware subscribes to (`ros2 launch eye_display
demo_dual.launch.py`). The expression stays until the next one is set.

The names must be in the `names:` of the eye_asset_file the eye_display
launch loaded (default.yaml: normal, blink, surprised, sleepy, angry, sad,
happy), so they are configurable.
"""

from std_msgs.msg import String

DEFAULT_NAMES = ["normal", "blink", "surprised", "sleepy", "angry", "sad", "happy"]
DEFAULT_TOPICS = ["/right/eye_display/eye_status", "/left/eye_display/eye_status"]

# when to use which (Japanese, goes into the system prompt); names without a hint are listed bare
HINTS = {
    "normal": "普通の受け答え、説明、落ち着いているとき",
    "blink": "ちょっと考えるとき、とぼけるとき、軽い合図",
    "surprised": "驚いた、予想外、感心した",
    "sleepy": "眠い、疲れた、退屈、のんびり",
    "angry": "怒り、不満、怒ったふり",
    "sad": "悲しい、残念、同情、申し訳ない",
    "happy": "嬉しい、楽しい、笑う、歓迎、お礼",
}


def eye_prompt(names):
    return (
        "あなたは目(丸い画面の両目)の表情でも気持ちを表現できます。返答するたびに、必ず先に "
        "set_eye_expression を1回呼んで、その返答の気持ちに合う目の表情を選んでください。"
        "表情は次に変えるまで続きます。特に感情がないときは normal にします。使えるもの: "
        + "、".join(f"{n}({HINTS[n]})" if n in HINTS else n for n in names)
        + "。ツールの結果は読み上げず、目を変えたことにも触れないでください。"
    )


class Eyes:
    def __init__(self, node, names=None, topics=None):
        self.node = node
        self.names = list(names or DEFAULT_NAMES)
        self.pubs = [node.create_publisher(String, t, 10) for t in (topics or DEFAULT_TOPICS)]
        self.current = None
        self.prompt = eye_prompt(self.names)

        # Gemini builds the tool schema (name, description) from this signature and docstring
        def set_eye_expression(expression: str) -> str:
            """Change the expression shown on the robot's eyes (round displays) to express a feeling.

            The expression stays until it is changed again.

            Args:
                expression: which expression to show, exactly one of: {names}.

            Returns:
                Whether the expression was set.
            """
            return self.set(expression)

        # (the SDK cannot validate Literal / Enum arguments of a callable, so names are in the doc)
        set_eye_expression.__doc__ = set_eye_expression.__doc__.format(names=", ".join(self.names))
        self.tool = set_eye_expression

    def set(self, expression):
        expression = (expression or "").strip().lower()
        if expression not in self.names:
            return f"error: unknown expression {expression!r}; use one of {self.names}"
        if not any(p.get_subscription_count() for p in self.pubs):
            self.node.get_logger().warn(
                "no eye_display subscribes to the eye topics "
                "(eye launch not running, or a different ROS_DOMAIN_ID)",
                throttle_duration_sec=30.0)
            return "unavailable: the eye displays are not connected"
        for p in self.pubs:
            p.publish(String(data=expression))
        if expression != self.current:
            self.node.get_logger().info(f"eyes: {expression}")
        self.current = expression
        return "set"
