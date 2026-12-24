from module.config import RealRobotConfig


print(f"ハンド操作: {RealRobotConfig.move_hand}")
print(f"アーム操作: {RealRobotConfig.move_arm}")
print(f"足回り操作: {RealRobotConfig.move_base}")
print(f"カメラ起動: {RealRobotConfig.get_camera}")
print(f"debug表示: {RealRobotConfig.show_debug}")
print(f"rosbag取得: {RealRobotConfig.get_rosbag}")
print(f"simモード: {RealRobotConfig.sim}")
print(f"画像debugモード: {RealRobotConfig.debug_mode}")