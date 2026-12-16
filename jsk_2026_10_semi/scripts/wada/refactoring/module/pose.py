from module.pose_config import UpperBodyPoseConfig as Config


class UpperBodyPose:

    @staticmethod
    def make_pose(
        left: tuple,
        right: tuple,
        waist: tuple = Config.WAIST
    ) -> dict[str, float]:

        if len(left) != 7 or len(right) != 7 or len(waist) != 3:
            raise ValueError("Invalid joint angle count")

        target = {
            "waist_yaw_joint": waist[0],
            "waist_roll_joint": waist[1],
            "waist_pitch_joint": waist[2],
        }

        for name, angle in zip(Config.ARM_JOINT_NAMES, left):
            target[f"left_{name}"] = angle

        for name, angle in zip(Config.ARM_JOINT_NAMES, right):
            target[f"right_{name}"] = angle

        return target

    @staticmethod
    def interpolate(table: dict, level: float) -> tuple:

        levels = sorted(table.keys())

        if not levels[0] <= level <= levels[-1]:
            raise ValueError(f"Invalid pose level: {level}")

        if level in table:
            return table[level]

        for low, high in zip(levels[:-1], levels[1:]):

            if low <= level <= high:

                ratio = (level - low) / (high - low)

                return tuple(
                    (1.0 - ratio) * a + ratio * b
                    for a, b in zip(table[low], table[high])
                )

        raise ValueError(f"Invalid pose level: {level}")

    @classmethod
    def bag_approach(cls, level: float):

        return cls.make_pose(
            cls.interpolate(Config.BAG_APPROACH_LEFT, level),
            cls.interpolate(Config.BAG_RIGHT, level),
        )

    @classmethod
    def bag_reach(cls, level: float):

        return cls.make_pose(
            cls.interpolate(Config.BAG_REACH_LEFT, level),
            cls.interpolate(Config.BAG_RIGHT, level),
        )
    
    @classmethod
    def bag_catch(cls, level: float):

        return cls.make_pose(
            cls.interpolate(Config.BAG_CATCH_LEFT, level),
            cls.interpolate(Config.BAG_RIGHT, level),
        )

    @classmethod
    def bag_lower(cls):

        return cls.make_pose(
            Config.BAG_LOWER_LEFT,
            Config.RIGHT_DEFAULT,
        )

    @classmethod
    def bag_down(cls):

        return cls.make_pose(
            Config.LEFT_BAG_DOWN,
            Config.RIGHT_BAG_DOWN,
        )

    @classmethod
    def gift_approach(cls, level: float):

        return cls.make_pose(
            Config.LEFT_BAG_DOWN,
            cls.interpolate(Config.GIFT_APPROACH_RIGHT, level),
        )

    @classmethod
    def gift_sweep(cls, level: float):

        return cls.make_pose(
            Config.LEFT_BAG_DOWN,
            cls.interpolate(Config.GIFT_SWEEP_RIGHT, level),
        )

    @classmethod
    def gift_drop(cls, level: float):

        return cls.make_pose(
            Config.LEFT_BAG_DOWN,
            cls.interpolate(Config.GIFT_DROP_RIGHT, level),
        )