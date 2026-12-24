from g1_animation.animations import (ANIMATIONS, JOINT_NAMES, LIMITS, MAX_SPEED, NAMES,
                                     NEUTRAL, keyframes, sample)

REQUIRED = {'butler', 'talking', 'laughing', 'happy', 'smile', 'grin', 'crying',
            'surprised', 'angry'}


def test_names():
    assert REQUIRED == set(NAMES)


def test_every_animation_is_in_limits_and_ends_neutral():
    for name in NAMES:
        frames = keyframes(name, NEUTRAL)
        assert frames[-1][1] == NEUTRAL
        for _, pose in frames:
            assert set(pose) == set(JOINT_NAMES)
            for n, v in pose.items():
                lo, hi = LIMITS[n]
                assert lo <= v <= hi, (name, n, v)


def test_samples_are_dense_and_increasing():
    pts = sample(keyframes('happy', NEUTRAL), 20.0)
    ts = [t for t, _ in pts]
    assert ts == sorted(ts) and ts[-1] == keyframes('happy', NEUTRAL)[-1][0]
    assert all(b - a < 0.06 for a, b in zip(ts, ts[1:]))


def test_first_move_is_rate_limited():
    far = dict(NEUTRAL, left_shoulder_pitch_joint=-2.5)
    pts = keyframes('smile', far)
    assert pts[1][0] >= 2.5 / MAX_SPEED * 0.9


def test_loops_follow_duration_and_speed():
    short = keyframes('talking', NEUTRAL, duration=3.0)[-1][0]
    long = keyframes('talking', NEUTRAL, duration=12.0)[-1][0]
    fast = keyframes('talking', NEUTRAL, speed=2.0, duration=12.0)[-1][0]
    assert short < long and fast < long
    assert ANIMATIONS['smile'].cycle == []
