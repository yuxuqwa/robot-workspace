
# 启动服务器（如果 CAN 接口未配置，会报错，这是正常的）
./build_unitree/lyenbot_sdk_server_support_unitree_sdk --config config/lyenbot_sdk_23dof.yaml
./build_unitree/lyenbot_sdk_server_support_unitree_sdk --config config/lyenbot_sdk_unitree_imu.yaml


./build_unitree/control_support_unitree_sdk --domain 0 -n lo --robot lyenbot --slots 0 --print_rate 1 --robot_id 7


##
./build_unitree/dds_cmd_publisher_support_unitree_sdk --domain 0 --robot lyenbot

enable 0
pos 0 0.1
disable 0


##
./build_unitree/dds_state_subscriber_support_unitree_sdk --domain 0 --robot lyenbot --slots 0


./build_unitree/dds_cmd_subscriber_support_unitree_sdk --domain 0 --robot lyenbot --slots 0


