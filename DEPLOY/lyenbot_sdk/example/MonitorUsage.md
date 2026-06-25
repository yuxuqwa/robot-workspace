## dds_monitor使用
  ![alt text](image.png)
在命令行中实时显示lowstate和lowcmd数据。包括指令信息，关节角度，角速度、输出力矩、电机温度、IMU数据、阻抗模式下的kp、kd。

### 代码目录
    cd path/to/lyenbot_sdk/example/dds_cpp

  将dds_monitor.cpp和CMakeLists.txt放入该文件夹

    mkdir build && cd build

    cmake ..

    make -j16
### 启动

    ./dds_monitor_support_unitree_sdk --save-csv

    --rate:打印频率(建议10，避免刷屏)
    --save-csv:保存数据到csv中
    --csv-dir：数据保存地址
    --domain：默认0

  结束后csv数据保存在build目录下。
### 绘图

![alt text](image-1.png)

    python3 plot_dds_slots.py --csv_path path/to/csv
  
  图像文件与数据文件保存在一个文件夹下。
  双击打开即可
  
  可以点击图例选择是否显示该曲线和修改颜色、修改线宽。
  鼠标悬停曲线上，显示时间戳以及曲线数据。按住ctrl滑动滚轮可以单独放大、缩小图像。



### 

    

