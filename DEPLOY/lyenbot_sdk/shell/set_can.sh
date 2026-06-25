# 卸载干净
sudo ip link set can0 down 2>/dev/null
sudo ip link set can1 down 2>/dev/null
sudo ip link set can2 down 2>/dev/null
sudo ip link set can3 down 2>/dev/null
sudo rmmod gs_usb 2>/dev/null
sudo rmmod can-dev 2>/dev/null
sudo rmmod can 2>/dev/null

# 加载依赖
sudo modprobe can
sudo modprobe can-dev
sudo modprobe usbcore

# 加载 4 路驱动
sudo insmod ./gs_usb.ko

# 等 2 秒让硬件初始化
sleep 2

# 启动 CAN
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
sudo ip link set can1 type can bitrate 1000000
sudo ip link set can1 up
sudo ip link set can2 type can bitrate 1000000
sudo ip link set can2 up
sudo ip link set can3 type can bitrate 1000000
sudo ip link set can3 up

# 查看结果
ip link show | grep can
