import re
import numpy as np
import copy
# -------------------------- 1. 读取state/control文本数据 --------------------------
data_path = "/workspace/DEPLOY/unitree_rl_lab/deploy/robots/lyenbotlegs/build/mujoco_state.txt"  # 你的数据文件路径，和脚本同目录
control_list = []  # 存储所有control的13维数据

lines = -1
state = None

with open(data_path, 'r', encoding='utf-8') as f:
    for line in f.readlines():
        line = line.strip()
        if not line:
            continue

        num_array = np.array([float(num) for num in line.split()], dtype=np.float32)
        # 严格校验13维，避免数据异常
        if len(num_array) == 13:
            control_list.append(num_array)

control_data = np.vstack(control_list) if control_list else np.array([])

step = control_data.shape[0] // 8

result = []
for i in range(0, 9):
    result.append(copy.deepcopy(control_data[step * i]))


result = np.vstack(result)

np.savetxt(
    fname='/workspace/DEPLOY/unitree_rl_lab/deploy/robots/lyenbotlegs/build/mujoco_state_9.txt',  # 保存的文件名
    X=result,                 # 要保存的数组
    fmt='%.4f',               # 格式化：保留4位小数（和你之前的%8.4f匹配）
    delimiter=' ',            # 数值之间用空格分隔（和原始数据一致）
    header='''
left_hip_pitch_joint
right_hip_pitch_joint
waist_yaw_joint
left_hip_roll_joint
right_hip_roll_joint
left_hip_yaw_joint
right_hip_yaw_joint
left_knee_pitch_joint
right_knee_pitch_joint
left_ankle_pitch_joint
right_ankle_pitch_joint
left_ankle_roll_joint
right_ankle_roll_joint
            ''', # 头部注释：说明是13维state数据
    comments='# '             # 注释前缀（默认#，可设为''取消）
)
