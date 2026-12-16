"""Keyframe animations for the G1 upper body (waist + both arms). No ROS imports.

The G1 has no face and no neck, so every emotion is body language: waist
(yaw / roll / pitch) and arms. Joint conventions (checked with forward
kinematics of g1_29dof, pelvis frame, x forward / y left / z up):

  shoulder_pitch  negative raises the arm forward / up, positive swings it back
  shoulder_roll   left positive / right negative = outward
  shoulder_yaw    left negative / right positive = hand toward the body centre
  elbow           0 = forearm forward, negative raises the forearm, positive lowers it
  waist_pitch     positive = bow forward, waist_roll positive = lean left

Arms are written for the left side and mirrored to the right (`P`).

An animation = intro keyframes + a `cycle` repeated while `duration` lasts
(looping animations only) + an automatic return to NEUTRAL.
"""

from dataclasses import dataclass, field

WAIST = ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")
ARM = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
       "wrist_roll", "wrist_pitch", "wrist_yaw")
# order of the joints in every trajectory point (what upper_body_controller expects)
JOINT_NAMES = list(WAIST) + [f"{s}_{a}_joint" for s in ("left", "right") for a in ARM]

LIMITS = {  # [rad], from g1_29dof (right arm: roll / yaw / wrist_roll / wrist_yaw mirrored)
    "waist_yaw_joint": (-2.618, 2.618),
    "waist_roll_joint": (-0.52, 0.52),
    "waist_pitch_joint": (-0.52, 0.52),
}
for _s, _sg in (("left", 1), ("right", -1)):
    for _a, (_lo, _hi) in {
        "shoulder_pitch": (-3.0892, 2.6704),
        "shoulder_roll": (-1.5882, 2.2515),
        "shoulder_yaw": (-2.618, 2.618),
        "elbow": (-1.0472, 2.0944),
        "wrist_roll": (-1.9722, 1.9722),
        "wrist_pitch": (-1.6144, 1.6144),
        "wrist_yaw": (-1.6144, 1.6144),
    }.items():
        if _a in ("shoulder_roll", "shoulder_yaw", "wrist_roll", "wrist_yaw") and _sg < 0:
            _lo, _hi = -_hi, -_lo
        LIMITS[f"{_s}_{_a}_joint"] = (_lo, _hi)

MAX_SPEED = 1.5  # [rad/s] the first move from the current pose is slowed down to this


def mirror(arm):
    sp, sr, sy, el, wr, wp, wy = tuple(arm) + (0.0,) * (7 - len(arm))
    return (sp, -sr, -sy, el, -wr, wp, -wy)


def P(waist=(0.0, 0.0, 0.0), L=(0.1, 0.15, 0.0, 0.3), R=None):
    """Pose = {joint: rad}. L / R: shoulder pitch, roll, yaw, elbow[, wrist roll, pitch, yaw]."""
    L = tuple(L) + (0.0,) * (7 - len(L))
    R = mirror(L) if R is None else tuple(R) + (0.0,) * (7 - len(R))
    pose = dict(zip(WAIST, waist))
    pose.update({f"left_{a}_joint": v for a, v in zip(ARM, L)})
    pose.update({f"right_{a}_joint": v for a, v in zip(ARM, R)})
    return pose


NEUTRAL = P()

# hand positions below are in the pelvis frame, from forward kinematics
_CHEST = (-0.47, -0.04, -0.27, -0.3)  # hands together in front of the chest
_FACE = (-1.32, 0.26, 0.01, -0.25)  # hands at the face
_HIPS = (0.8, 0.22, 0.21, 0.04)  # hands on the hips
_BELLY = (0.01, -0.03, -0.36, -0.09)  # hands on the belly
_CHEER = (-2.48, 0.98, 0.24, 1.22)  # arms up in a V
_STARTLE = (-0.64, 0.93, 0.66, -0.31)  # hands up beside the shoulders
_CONVERSE = (-0.15, 0.3, 0.0, -0.45)  # forearms slightly raised, palms up


@dataclass
class Anim:
    description: str
    intro: list  # [(seconds to reach the pose, pose)]
    cycle: list = field(default_factory=list)  # repeated for `duration`
    duration: float = 0.0  # default length of the looping part [s]


ANIMATIONS = {
    "butler": Anim(
        "full-body butler greeting: right hand on the chest, left hand behind, deep bow, back up",
        [
            (1.3, P(L=(0.8, -0.3, 0.0, 0.4), R=(-0.3, 0.0, 0.8, -0.6))),
            (1.1, P((0, 0, 0.45), L=(0.8, -0.3, 0.0, 0.4), R=(-0.3, 0.0, 0.8, -0.6))),
            (1.5, P((0, 0, 0.45), L=(0.8, -0.3, 0.0, 0.4), R=(-0.3, 0.0, 0.8, -0.6))),
            (1.2, P(L=(0.8, -0.3, 0.0, 0.4), R=(-0.3, 0.0, 0.8, -0.6))),
            (0.5, P(L=(0.8, -0.3, 0.0, 0.4), R=(-0.3, 0.0, 0.8, -0.6))),
        ],
    ),
    "talking": Anim(
        "speaking: forearms raised, small alternating hand gestures and a little sway",
        [(0.7, P((0.0, 0.0, 0.03), _CONVERSE))],
        [
            (0.6, P((0.08, 0.0, 0.03), (-0.45, 0.3, 0.0, -0.8))),
            (0.6, P((0.0, 0.0, 0.03), _CONVERSE)),
            (0.6, P((-0.08, 0.0, 0.03), _CONVERSE, mirror((-0.45, 0.3, 0.0, -0.8)))),
            (0.6, P((0.0, 0.04, 0.03), _CONVERSE)),
        ],
        6.0,
    ),
    "laughing": Anim(
        "laughing out loud: hands on the belly, body shaking back and forth",
        [(0.6, P((0, 0, 0.1), _BELLY))],
        [
            (0.22, P((0, 0.06, 0.32), _BELLY)),
            (0.22, P((0, -0.06, 0.04), _BELLY)),
        ],
        3.5,
    ),
    "happy": Anim(
        "cheering: both arms up in a V, swaying side to side",
        [(0.8, P((0, 0, -0.1), _CHEER))],
        [
            (0.45, P((0.1, 0.18, -0.05), (-2.35, 0.98, 0.24, 1.22))),
            (0.45, P((-0.1, -0.18, -0.05), (-2.48, 0.98, 0.24, 1.22), mirror((-2.35, 0.98, 0.24, 1.22)))),
        ],
        3.0,
    ),
    "smile": Anim(
        "gentle smile: slight head tilt, arms softly open with palms up",
        [
            (1.0, P((0.05, 0.1, 0.05), (0.0, 0.4, 0.0, 0.1, -0.5))),
            (1.6, P((0.05, 0.1, 0.05), (0.0, 0.4, 0.0, 0.1, -0.5))),
        ],
    ),
    "grin": Anim(
        "mischievous grin: leaning in, hands rubbing together in front of the chest",
        [(0.8, P((0.0, 0.1, 0.2), _CHEST))],
        [
            (0.3, P((0.0, 0.1, 0.2), (_CHEST[0] + 0.12,) + _CHEST[1:], (_CHEST[0] - 0.12, 0.04, 0.27, -0.3))),
            (0.3, P((0.0, 0.1, 0.2), (_CHEST[0] - 0.12,) + _CHEST[1:], (_CHEST[0] + 0.12, 0.04, 0.27, -0.3))),
        ],
        2.5,
    ),
    "crying": Anim(
        "crying: hands at the face, shoulders sobbing",
        [(1.3, P((0.0, 0.0, 0.12), _FACE))],
        [
            (0.35, P((0.0, 0.05, 0.22), (_FACE[0], _FACE[1], _FACE[2], _FACE[3] - 0.1))),
            (0.35, P((0.0, -0.05, 0.06), (_FACE[0], _FACE[1], _FACE[2], _FACE[3] + 0.1))),
        ],
        5.0,
    ),
    "surprised": Anim(
        "surprised: jerks back with both hands up beside the shoulders",
        [
            (0.35, P((0, 0, -0.15), _STARTLE)),
            (1.4, P((0, 0, -0.15), _STARTLE)),
        ],
    ),
    "angry": Anim(
        "angry: hands on the hips, leaning forward, sharp head shakes",
        [(0.8, P((0, 0, 0.15), _HIPS))],
        [
            (0.3, P((0.35, 0, 0.2), _HIPS)),
            (0.3, P((-0.35, 0, 0.1), _HIPS)),
        ],
        3.5,
    ),
}

NAMES = list(ANIMATIONS)


def clamp(pose):
    return {n: max(LIMITS[n][0], min(LIMITS[n][1], v)) for n, v in pose.items()}


def keyframes(name, current, speed=1.0, duration=0.0):
    """[(t, pose)] with t = 0 at `current`; ends in NEUTRAL. Raises KeyError for unknown names."""
    a = ANIMATIONS[name]
    speed = speed if speed > 0 else 1.0
    seq = list(a.intro)
    if a.cycle:
        cycle_len = sum(dt for dt, _ in a.cycle)
        n = max(1, round((duration if duration > 0 else a.duration) * speed / cycle_len))
        seq += a.cycle * n
    seq.append((1.2, NEUTRAL))
    out, t, prev = [(0.0, dict(current))], 0.0, current
    for i, (dt, pose) in enumerate(seq):
        pose = clamp(pose)
        if i == 0:  # moving from wherever the arms are: never faster than MAX_SPEED
            dt = max(dt / speed, max(abs(pose[n] - prev[n]) for n in JOINT_NAMES) / MAX_SPEED)
        else:
            dt = dt / speed
        t += max(dt, 0.05)
        out.append((t, pose))
        prev = pose
    return out


def _smooth(x):
    return x * x * (3 - 2 * x)


def sample(frames, rate=20.0):
    """Dense [(t, {joint: rad})] with smoothstep easing between the keyframes."""
    out, dt = [], 1.0 / rate
    for (t0, p0), (t1, p1) in zip(frames, frames[1:]):
        k = max(1, round((t1 - t0) * rate))
        for i in range(1, k + 1):
            s = _smooth(i / k)
            out.append((t0 + (t1 - t0) * i / k, {n: p0[n] + s * (p1[n] - p0[n]) for n in JOINT_NAMES}))
    return out
