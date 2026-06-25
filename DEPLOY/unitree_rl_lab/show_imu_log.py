import re
import numpy as np
import matplotlib.pyplot as plt
import tkinter as tk
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
# -------------------------- 1. 读取state/control文本数据 --------------------------
# data_path = "/workspace/DEPLOY/unitree_rl_lab/deploy/robots/lyenbotlegs/build/RLBase_logout_lyenbotlegs.txt"  # 你的数据文件路径，和脚本同目录
data_path = "/home/lyenbot-12/workspace/DEPLOY/unitree_rl_lab/deploy/robots/lyenbotlegs/build/Lyenbot_Velocity2_20260328_162849.log"

# 正则匹配：提取state/control后的所有浮点数值（支持正负、小数、多空格分隔）
pattern = re.compile(r'(ang_vel|gravity_b|quat_w):\s+([-+0-9.eE\s]+)')

lines = -1

ang_vel_list = []
gravity_b_list = []
quat_w_list = []


ang_vel = None
gravity_b = None

with open(data_path, 'r', encoding='utf-8') as f:
    for line in f.readlines():
        line = line.strip()
        if not line:
            continue
        match = pattern.search(line)
        if match:
            data_type = match.group(1)
            num_str = match.group(2)
            # 转换为浮点数组，自动忽略多余空格
            num_array = np.array([float(num) for num in num_str.split()], dtype=np.float64)
            # 严格校验13维，避免数据异常
            if data_type == 'ang_vel':
                ang_vel = num_array
                if ang_vel.shape[0] != 3:
                    raise Exception(" not 3")
            elif data_type == 'gravity_b':
                gravity_b = num_array
                if gravity_b.shape[0] != 3:
                    raise Exception(" not 3")
            elif data_type == 'quat_w':
                quat_w = num_array
                if quat_w.shape[0] != 4:
                    raise Exception(" not 4")

                ang_vel_list.append(ang_vel)
                gravity_b_list.append(gravity_b)
                quat_w_list.append(quat_w)

                ang_vel = None
                gravity_b = None

ang_vel_list = np.vstack(ang_vel_list) if ang_vel_list else np.array([])
gravity_b_list = np.vstack(gravity_b_list) if gravity_b_list else np.array([])
quat_w_list = np.vstack(quat_w_list) if quat_w_list else np.array([])


imu = np.concatenate((ang_vel_list, gravity_b_list, quat_w_list), axis = -1)
start = 8000
end = 15000

imu = imu[start: end]

time_step = np.arange(1, imu.shape[0] +1)  # 生成x轴时间步（从1开始）

root = tk.Tk()
root.geometry("1200x800")  # 窗口初始大小：宽1200，高800（可手动拖动放大）

# 创建画布：13行1列，共享x轴（关键：sharex='all'，实现联动缩放/滑动）
fig = Figure(figsize=(16, 39), dpi=100)
# ========== 核心正确代码：普通循环创建共享x轴的13行子图 ==========
axes = []  # 先初始化空列表，避免提前引用
for i in range(imu.shape[-1]):
    if i == 0:
        # 第1个子图：无共享x轴，作为基准
        ax = fig.add_subplot(imu.shape[-1], 1, i+1)
    else:
        # 后续所有子图：共享第0个子图的x轴，实现联动
        ax = fig.add_subplot(imu.shape[-1], 1, i+1, sharex=axes[0])
    axes.append(ax)  # 逐个添加到axes列表

# 全局设置中文/负号显示
plt.rcParams['font.sans-serif'] = ['SimHei']  # Windows
# plt.rcParams['font.sans-serif'] = ['Arial Unicode MS']  # Mac/Linux
plt.rcParams['axes.unicode_minus'] = False


# -------------------------- 3. 循环绘制13行子图 --------------------------
for i in range(imu.shape[-1]):
    ax = axes[i]
    # 绘制state/control曲线，优化样式
    ax.plot(time_step, imu[:, i], 'b-', marker='o', markersize=0.5, linewidth=0.5, label='state', alpha=0.8)
    # 子图标注
    # ax.set_title(f'第{i+1}维 State & Control 对比', fontsize=14, fontweight='bold', pad=10)
    ax.set_ylabel('数值', fontsize=12, labelpad=6)
    ax.legend(loc='best', fontsize=11)
    ax.grid(True, linestyle='-', alpha=0.3)
    ax.tick_params(labelsize=11)
# 最后一行子图显示x轴标签（共享x轴后仅需设置一次）
axes[-1].set_xlabel('时间步', fontsize=12, labelpad=6)

# 调整子图间距，避免重叠
fig.subplots_adjust(wspace=0.1, hspace=0.4, top=0.97, bottom=0.02)
# 添加全局大标题
# fig.suptitle('机器人 State & Control 13维数值对比（13行联动滚动）', fontsize=22, fontweight='bold', y=0.995)

# -------------------------- 4. 绑定画布与滚动条（实现滚动功能） --------------------------
# 创建滚动条框架（垂直滚动+水平滚动，双滚动条）
frame = tk.Frame(root)
frame.pack(fill=tk.BOTH, expand=tk.YES)
# 垂直滚动条（纵向翻页13行子图）
v_scroll = tk.Scrollbar(frame, orient=tk.VERTICAL)
v_scroll.pack(side=tk.RIGHT, fill=tk.Y)
# 水平滚动条（横向滑动x轴时间步）
h_scroll = tk.Scrollbar(frame, orient=tk.HORIZONTAL)
h_scroll.pack(side=tk.BOTTOM, fill=tk.X)

# 将Matplotlib画布嵌入Tkinter框架
canvas = FigureCanvasTkAgg(fig, master=frame)
canvas.get_tk_widget().pack(side=tk.LEFT, fill=tk.BOTH, expand=tk.YES)
# 绑定滚动条与画布
canvas.get_tk_widget().config(yscrollcommand=v_scroll.set, xscrollcommand=h_scroll.set)
v_scroll.config(command=canvas.get_tk_widget().yview)
h_scroll.config(command=canvas.get_tk_widget().xview)
# 初始化画布滚动范围
canvas.get_tk_widget().yview_moveto(0)
canvas.get_tk_widget().xview_moveto(0)

# -------------------------- 5. 保存高清图片+运行窗口 --------------------------
# 可选：保存绘图结果到本地（300dpi高清）
fig.savefig('robot_state_control_13row_scroll.png', dpi=300, bbox_inches='tight')
# 运行Tkinter主循环（保持窗口打开）
tk.mainloop()

