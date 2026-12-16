"""Gemini function calling -> g1_animation action server.

`Animator.play_animation` is handed to Gemini as a tool. It only sends the
goal (the robot keeps talking while it moves) and returns at once; a new
animation preempts the running one on the server.
"""


try:  # needs g1_animation(_interfaces) built and sourced
    from g1_animation.animations import ANIMATIONS, NAMES
    from g1_animation_interfaces.action import Animate
    from rclpy.action import ActionClient
except ImportError:  # chat still works, just without gestures
    ANIMATIONS, NAMES, Animate = {}, [], None

# when to use which (Japanese, goes into the system prompt)
HINTS = {
    "butler": "挨拶、お辞儀、お礼、案内を始めるとき、締めくくり",
    "talking": "説明や雑談で話している間",
    "laughing": "おかしいとき、冗談への反応",
    "happy": "嬉しい、盛り上がる、お祝い",
    "smile": "穏やかな好意、同意、受け入れ",
    "grin": "いたずらっぽい、得意げ、含みのある話",
    "crying": "悲しい、同情、残念なとき",
    "surprised": "予想外のことを言われたとき",
    "angry": "怒り、不満、冗談で怒ったふりをするとき",
}

ANIMATION_PROMPT = (
    "あなたは体の動きで感情を表現できます。返答するたびに、必ず先に play_animation を1回呼んで、"
    "その返答の気持ちに合う動きを選んでください(動きは話しながら実行されます)。"
    "特に感情がない普通の受け答えや説明は talking にします。使えるもの: "
    + "、".join(f"{n}({HINTS.get(n, ANIMATIONS[n].description)})" for n in NAMES)
    + "。ツールの結果は読み上げず、動かしたことにも触れないでください。"
)


class Animator:
    def __init__(self, node, action="/g1_animation/animate"):
        self.node = node
        self.client = ActionClient(node, Animate, action)

        # Gemini builds the tool schema (name, description) from this signature and docstring
        def play_animation(animation: str, speed: float = 1.0) -> str:
            """Make the robot play a body animation (arms and waist) that expresses an emotion or gesture.

            The animation runs while the robot speaks and replaces any running one.

            Args:
                animation: which animation to play, exactly one of: {names}.
                speed: playback speed, 1.0 = normal, 0.5 = slow, 2.0 = fast.

            Returns:
                Whether the animation was started.
            """
            return self.play(animation, speed)

        # (the SDK cannot validate Literal / Enum arguments of a callable, so names are in the doc)
        play_animation.__doc__ = play_animation.__doc__.format(names=", ".join(NAMES))
        self.tool = play_animation

    def play(self, animation, speed=1.0):
        if animation not in ANIMATIONS:
            return f"error: unknown animation {animation!r}; use one of {NAMES}"
        if not self.client.server_is_ready():
            self.node.get_logger().warn("animation server is not running")
            return "unavailable: the animation server is not running"
        goal = Animate.Goal(name=animation, speed=float(speed) if speed > 0 else 1.0)
        self.node.get_logger().info(f"animation: {animation}")
        self.client.send_goal_async(goal)
        return "started"
