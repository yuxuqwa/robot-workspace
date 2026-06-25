# ============================================================
# 改进版 velocity_ext.py — 基于 baseline_bodymass 的优化
# 保留所有已有奖励函数，只做添加和参数调整
# ============================================================

from . import velocity_env_cfg
from isaaclab.utils import configclass
from unitree_rl_lab.tasks.locomotionv2.mdp import rewards_ext
from unitree_rl_lab.tasks.locomotionv2.mdp import commands
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.envs.mdp import rewards as mdp_rewards

# ---- 30 关节基础 ----

@configclass
class Robot30EnvCfg(velocity_env_cfg.Robot30EnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.rewards.penalty_feet_orientation.weight = -3.0
        self.rewards.reward_feet_clearance.weight = 0.5
        self.rewards.penalize_feet_forces.weight = -0.03
        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance

@configclass
class Robot30PlayEnvCfg(velocity_env_cfg.Robot30PlayEnvCfg):
    def __post_init__(self):
        super().__post_init__()

# ---- 30 关节 v2 ----

@configclass
class Robot30Env2Cfg(Robot30EnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.rewards.penalty_feet_orientation.weight = -3.0
        self.rewards.reward_feet_clearance.weight = 0.5
        self.rewards.penalize_feet_forces.weight = -0.03
        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance
        self.rewards.reward_feet_clearance.params["target_height"] = 0.08
        self.rewards.penalize_feet_clearance.params["target_height"] = 0.08
        self.rewards.feet_width = RewTerm(
            func=rewards_ext.reward_feet_width,
            weight=0.5,
            params={
                "asset_cfg": SceneEntityCfg(
                    "robot", body_names=[
                        "left_knee_pitch_link", "right_knee_pitch_link",
                        "left_ankle_roll_link", "right_ankle_roll_link",
                    ], preserve_order=True),
                "target_width": 0.275,
                "std": 0.12
            },
        )

@configclass
class Robot30PlayEnv2Cfg(Robot30PlayEnvCfg):
    def __post_init__(self):
        super().__post_init__()

@configclass
class Robot30Env3Cfg(Robot30Env2Cfg):
    def __post_init__(self):
        super().__post_init__()
        self.commands.base_velocity.period = 0.8

@configclass
class Robot30PlayEnv3Cfg(Robot30PlayEnv2Cfg):
    def __post_init__(self):
        super().__post_init__()
        self.commands.base_velocity.period = 0.8

# ---- 48 关节（原始）----

from unitree_rl_lab.assets.robots.lyenbot_legs_48 import LYENBOT_CFG as ROBOT48_CFG

@configclass
class Robot48Env3Cfg(Robot30Env3Cfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = ROBOT48_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

@configclass
class Robot48PlayEnv3Cfg(Robot30PlayEnv3Cfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = ROBOT48_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

# ---- 48 关节 v4 ----

@configclass
class Robot48Env4Cfg(Robot48Env3Cfg):
    def __post_init__(self):
        super().__post_init__()
        self.commands.base_velocity.period = 0.6
        self.rewards.reward_feet_clearance.params["target_height"] = 0.05
        self.rewards.penalize_feet_clearance.params["target_height"] = 0.05
        self.scene.robot = ROBOT48_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

@configclass
class Robot48PlayEnv4Cfg(Robot48PlayEnv3Cfg):
    def __post_init__(self):
        super().__post_init__()
        self.commands.base_velocity.period = 0.6
        self.rewards.reward_feet_clearance.params["target_height"] = 0.05
        self.rewards.penalize_feet_clearance.params["target_height"] = 0.05
        self.scene.robot = ROBOT48_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

# ---- 48 关节 knee3 ----

from unitree_rl_lab.assets.robots.lyenbot_legs_48_knee3 import LYENBOT_CFG as ROBOT48NEW_CFG

@configclass
class Robot48New3EnvCfg(Robot48Env4Cfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = ROBOT48NEW_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.rewards.feet_width = RewTerm(
            func=rewards_ext.reward_feet_width,
            weight=0.3,
            params={
                "asset_cfg": SceneEntityCfg(
                    "robot", body_names=[
                        "left_knee_pitch_link", "right_knee_pitch_link",
                        "left_ankle_roll_link", "right_ankle_roll_link",
                    ], preserve_order=True),
                "target_width": 0.232,
                "std": 0.12,
            }
        )
        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance


@configclass
class Robot48New3PlayEnvCfg(Robot48PlayEnv4Cfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = ROBOT48NEW_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance


# ---- 原始 v4-round3 配置 ----

@configclass
class Robot48New3_2EnvCfg(Robot48New3EnvCfg):
    def __post_init__(self):
        super().__post_init__()

        self.scene.robot = ROBOT48NEW_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.commands.base_velocity.period = 1.0
        self.commands.base_velocity.ranges = commands.CommandWithPhaseCfg.Ranges(
            lin_vel_x=(-0.35, 0.35),
            lin_vel_y=(-0.18, 0.18),
            ang_vel_z=(-0.5, 0.5)
        )
        self.rewards.base_height.weight = -13.0
        self.rewards.base_height.params["target_height"] = 0.87
        self.rewards.flat_orientation_l2.weight = -7.0
        self.rewards.base_angular_velocity.weight = -0.15
        self.rewards.base_linear_velocity.weight = -2.2
        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance
        self.rewards.reward_feet_clearance.weight = 0.68
        self.rewards.penalize_feet_clearance.weight = -0.26
        self.rewards.reward_feet_clearance.params["target_height"] = 0.065
        self.rewards.penalize_feet_clearance.params["target_height"] = 0.065
        self.rewards.action_rate.weight = -0.07
        self.rewards.energy.weight = -1.9e-5


@configclass
class Robot48New3_2PlayEnvCfg(Robot48New3PlayEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = ROBOT48NEW_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.episode_length_s = 30.0
        self.commands.base_velocity.ranges = commands.CommandWithPhaseCfg.Ranges(
            lin_vel_x=(-0.35, 0.35),
            lin_vel_y=(-0.18, 0.18),
            ang_vel_z=(-0.5, 0.5)
        )
        self.actions.JointPositionAction.scale = 0.28
        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance
        self.rewards.reward_feet_clearance.weight = 0.70
        self.rewards.penalize_feet_clearance.weight = -0.28
        self.rewards.reward_feet_clearance.params["target_height"] = 0.065
        self.rewards.penalize_feet_clearance.params["target_height"] = 0.065
        self.rewards.feet_width.weight = 0.4
        self.rewards.feet_width.params["target_width"] = 0.24
        self.rewards.action_rate.weight = -0.06


# ============================================================
# 🎯 改进配置 v5 — 基于 Robot48New3_2EnvCfg 的优化
#    保留所有已有奖励，只做添加/调整
# ============================================================

@configclass
class Robot48New3_5EnvCfg(Robot48New3_2EnvCfg):
    """改进版：解决奖励退化 + 步态差 + 课程退化的三大问题"""

    def __post_init__(self):
        super().__post_init__()

        self.scene.robot = ROBOT48NEW_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

        # ===== 1. 步态周期调整 =====
        # 0.8s 周期更自然，机器人更容易学好
        self.commands.base_velocity.period = 0.8

        # ===== 2. 速度范围更合理 =====
        # 不保守但也不激进
        self.commands.base_velocity.ranges = commands.CommandWithPhaseCfg.Ranges(
            lin_vel_x=(0.0, 0.6),        # 仅向前
            lin_vel_y=(-0.2, 0.2),
            ang_vel_z=(-0.8, 0.8)
        )
        self.commands.base_velocity.limit_ranges = commands.CommandWithPhaseCfg.Ranges(
            lin_vel_x=(0.0, 1.2),
            lin_vel_y=(-0.6, 0.6),
            ang_vel_z=(-1.5, 1.5)
        )

        # 降低站立比例，更多时间走路
        self.commands.base_velocity.rel_standing_envs = 0.15

        # ===== 3. 🏆 奖励调整 =====
        # --- 存活 ---
        self.rewards.alive.weight = 0.3           # 0.15 → 0.3 活着的奖励翻倍

        # --- 速度跟踪 ---
        self.rewards.track_lin_vel_xy.weight = 2.5   # 2.0 → 2.5
        self.rewards.track_ang_vel_z.weight = 2.0    # 1.8 → 2.0

        # --- 步态 ---
        self.rewards.reward_gait.weight = 0.4        # 0.25 → 0.4
        self.rewards.penalize_gait.weight = -0.35    # -0.2 → -0.35

        # --- 机身 ---
        self.rewards.flat_orientation_l2.weight = -4.0  # -7.0 → -4.0 允许小幅倾斜
        self.rewards.base_height.weight = -8.0           # -13.0 → -8.0
        self.rewards.base_height.params["target_height"] = 0.84  # 0.87 → 0.84

        # --- 足端 ---
        self.rewards.reward_feet_clearance.weight = 0.5    # 0.68 → 0.5
        self.rewards.penalize_feet_clearance.weight = -0.2  # -0.26 → -0.2
        self.rewards.reward_feet_clearance.params["target_height"] = 0.055  # 0.065 → 0.055
        self.rewards.penalize_feet_clearance.params["target_height"] = 0.055
        self.rewards.penalty_feet_orientation.weight = -2.0  # -2.0（不变）

        # --- 动作 ---
        self.rewards.action_rate.weight = -0.03    # -0.07 → -0.03 允许更灵活

        # --- 足宽 ---
        self.rewards.feet_width.weight = 0.35       # 0.3 → 0.35

        # --- 关节限制 ---
        self.rewards.dof_pos_limits.weight = -3.0   # -5.0 → -3.0（不要过度惩罚接近极限）

        # ===== 4. 新增奖励函数 =====

        # 4a. 落地冲击惩罚（rewards_ext.py 中已定义）
        self.rewards.reward_foot_impact = RewTerm(
            func=rewards_ext.reward_foot_impact_velocity,
            weight=-0.3,
            params={
                "command_name": "base_velocity",
                "asset_cfg": SceneEntityCfg(
                    "robot",
                    body_names=["left_foot_contact_point", "right_foot_contact_point"],
                    preserve_order=True,
                ),
            },
        )

        # 4b. 对称性奖励（左右脚对称行走）
        self.rewards.symmetry = RewTerm(
            func=rewards_ext.reward_angle_zero,
            weight=3.0,
            params={
                "std": 0.1,
                "asset_cfg": SceneEntityCfg(
                    "robot",
                    joint_names=[
                        "left_hip_pitch_joint", "right_hip_pitch_joint",
                        "left_knee_pitch_joint", "right_knee_pitch_joint",
                        "left_ankle_pitch_joint", "right_ankle_pitch_joint",
                    ],
                    preserve_order=True,
                ),
            }
        )

        # 4c. 能量惩罚减轻（让机器人可以更自由地探索动作）
        self.rewards.energy.weight = -1.0e-5   # -1.9e-5 → -1.0e-5

        # ===== 5. 课程调整 =====
        # 让地形难度进展更平滑
        self.commands.base_velocity.resampling_time_range = (10.0, 15.0)  # (8,12) → (10,15)

        # ===== 6. 事件随机化调整 =====
        # 减少推力强度
        self.events.push_robot.params["velocity_range"] = {
            "x": (-0.6, 0.6),
            "y": (-0.6, 0.6),
        }

        # 减少重置时的外力扰动
        self.events.base_external_force_torque.params["force_range"] = (-5.0, 5.0)  # (-8,8) → (-5,5)

        # 减少质量随机化幅度
        self.events.mass.params["mass_distribution_params"] = (0.7, 1.4)  # (0.55,1.6) → (0.7,1.4)


@configclass
class Robot48New3_5PlayEnvCfg(Robot48New3PlayEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = ROBOT48NEW_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.episode_length_s = 30.0

        # 速度范围与 training 一致
        self.commands.base_velocity.ranges = commands.CommandWithPhaseCfg.Ranges(
            lin_vel_x=(0.0, 0.6),
            lin_vel_y=(-0.2, 0.2),
            ang_vel_z=(-0.8, 0.8)
        )

        # 动作幅度 - 与 Training 一致
        self.actions.JointPositionAction.scale = 0.25

        # 足端参数
        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance
        self.rewards.reward_feet_clearance.weight = 0.5
        self.rewards.penalize_feet_clearance.weight = -0.2
        self.rewards.reward_feet_clearance.params["target_height"] = 0.055
        self.rewards.penalize_feet_clearance.params["target_height"] = 0.055

        # 足宽
        self.rewards.feet_width.weight = 0.4
        self.rewards.feet_width.params["target_width"] = 0.24

        # 动作平滑
        self.rewards.action_rate.weight = -0.03

        # 对称性
        self.rewards.symmetry = RewTerm(
            func=rewards_ext.reward_angle_zero,
            weight=3.0,
            params={
                "std": 0.1,
                "asset_cfg": SceneEntityCfg(
                    "robot",
                    joint_names=[
                        "left_hip_pitch_joint", "right_hip_pitch_joint",
                        "left_knee_pitch_joint", "right_knee_pitch_joint",
                        "left_ankle_pitch_joint", "right_ankle_pitch_joint",
                    ],
                    preserve_order=True,
                ),
            }
        )

        # 落地冲击（play 时减轻）
        self.rewards.reward_foot_impact = RewTerm(
            func=rewards_ext.reward_foot_impact_velocity,
            weight=-0.2,
            params={
                "command_name": "base_velocity",
                "asset_cfg": SceneEntityCfg(
                    "robot",
                    body_names=["left_foot_contact_point", "right_foot_contact_point"],
                    preserve_order=True,
                ),
            },
        )
