# 通常のbash設定を読み込む
source ~/.bashrc

cd ~/semi_ws
source .foryolo/bin/activate
source install/setup.bash
#source ~/ros2_ws/install/setup.bash
source ~/semi_ws/install/setup.bash

export ROS_DOMAIN_ID=164
export FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

echo "有線接続を確認してください"
ros2 topic list
echo "ROS 2の初期化が完了しました"
echo 'ros2 topic listで指定されたものが見つからない場合:'
echo 'ps aux |grep ROS'
echo 'env |grep ROS'
echo 'ros2 topic list --spin-time 10 --no-daemon'
echo 'controllerがgear_sonic_controllerになっているかを確認しましょう'
sleep 3
echo \"ros2 service call /gear_sonic_interface/enable_control std_srvs/srv/SetBool '{data: true}'\"

python refactoring/start_checker.py