from . import velocity_env_cfg
from isaaclab.utils import configclass
from unitree_rl_lab.tasks.locomotionv2.mdp import rewards_ext
from unitree_rl_lab.tasks.locomotionv2.mdp import commands
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg

@configclass
class Robot30EnvCfg(velocity_env_cfg.Robot30EnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.rewards.penalty_feet_orientation.weight = -3.0
        self.rewards.reward_feet_clearance.weight = 0.5
        self.rewards.penalize_feet_forces.weight = -0.03
        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance_v2
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance_v2

@configclass
class Robot30PlayEnvCfg(velocity_env_cfg.Robot30PlayEnvCfg):
    def __post_init__(self):
        super().__post_init__()

@configclass
class Robot30Env2Cfg(Robot30EnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.rewards.penalty_feet_orientation.weight = -3.0
        self.rewards.reward_feet_clearance.weight = 0.5
        self.rewards.penalize_feet_forces.weight = -0.03
        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance_v2
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance_v2

        self.rewards.reward_feet_clearance.params["target_height"] = 0.08
        self.rewards.penalize_feet_clearance.params["target_height"] = 0.08

        self.rewards.feet_width = RewTerm(
        func=rewards_ext.reward_feet_width,
        weight=0.5,
        params={
            "asset_cfg":
            SceneEntityCfg("robot", body_names=[
                "left_knee_pitch_link",
                "right_knee_pitch_link",
                "left_ankle_roll_link",
                "right_ankle_roll_link"],
            preserve_order=True),
            "target_width": 0.275, # 0.32, # 0.23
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

from unitree_rl_lab.assets.robots.lyenbot_legs_48_knee3 import LYENBOT_CFG as ROBOT48NEW_CFG

@configclass
class Robot48New3EnvCfg(Robot48Env4Cfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = ROBOT48NEW_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

        # ====================== 核心：提高速度指令范围 ======================
        self.commands.base_velocity.ranges = commands.CommandWithPhaseCfg.Ranges(
            lin_vel_x=(-0.65, 0.65),   # 目标支持到 0.6+ m/s
            lin_vel_y=(-0.45, 0.45),
            ang_vel_z=(-1.8, 1.8)
        )

        # 加强速度跟踪奖励
        self.rewards.track_lin_vel_xy.weight = 2.2
        self.rewards.track_lin_vel_xy.params["std"] = 0.32

        self.rewards.track_ang_vel_z.weight = 2.0
        self.rewards.track_ang_vel_z.params["std"] = 0.35

        # 足部宽度奖励（适合你的 48_knee3 机器人）
        self.rewards.feet_width = RewTerm(
            func=rewards_ext.reward_feet_width,
            weight=0.35,
            params={
                "asset_cfg": SceneEntityCfg(
                    "robot",
                    body_names=[
                        "left_knee_pitch_link",
                        "right_knee_pitch_link",
                        "left_ankle_roll_link",
                        "right_ankle_roll_link"
                    ],
                    preserve_order=True
                ),
                "target_width": 0.235,   # 根据你机器人实际腿宽微调
                "std": 0.13,
            }
        )

        # 足部抬高保持原来设置
        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance
        self.rewards.reward_feet_clearance.weight = 0.28
        self.rewards.penalize_feet_clearance.weight = -0.09

        # 稍微放松能量惩罚，让高速时更敢发力
        self.rewards.energy.weight = -1.2e-5


@configclass
class Robot48New3PlayEnvCfg(Robot48PlayEnv4Cfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = ROBOT48NEW_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance



@configclass
class Robot48New3_2EnvCfg(Robot48New3EnvCfg):
    def __post_init__(self):
        super().__post_init__()
        
        # 先把速度范围降下来，避免策略崩溃
        self.commands.base_velocity.ranges = commands.CommandWithPhaseCfg.Ranges(
            lin_vel_x=(-0.30, 0.30),   # ← 先保守一点，后面慢慢提
            lin_vel_y=(-0.30, 0.30),
            ang_vel_z=(-1.2, 1.2)
        )

        # 重点加强抬脚奖励
        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance_v2
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance_v2
        self.rewards.reward_feet_clearance.weight = 0.55      # 明显加强
        self.rewards.penalize_feet_clearance.weight = -0.18
        self.rewards.reward_feet_clearance.params["target_height"] = 0.06
        self.rewards.penalize_feet_clearance.params["target_height"] = 0.06

        # 足部宽度保持
        self.rewards.feet_width.weight = 0.40
        self.rewards.feet_width.params["target_width"] = 0.24


# @configclass
# class Robot48New3_2PlayEnvCfg(Robot48New3PlayEnvCfg):
#     def __post_init__(self):
#         super().__post_init__()
#         self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance_v2
#         self.rewards.penalize_feet_clearance.func = rewards_ext.reward_foot_clearance_v2


@configclass
class Robot48New3_2PlayEnvCfg(Robot48New3PlayEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = ROBOT48NEW_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

        # Play 必须和训练完全一致！
        self.commands.base_velocity.ranges = commands.CommandWithPhaseCfg.Ranges(
            lin_vel_x=(-0.30, 0.30),
            lin_vel_y=(-0.30, 0.30),
            ang_vel_z=(-1.2, 1.2)
        )

        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance_v2
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance_v2

        self.rewards.feet_width = RewTerm(
            func=rewards_ext.reward_feet_width,
            weight=0.40,
            params={
                "asset_cfg": SceneEntityCfg(
                    "robot",
                    body_names=[
                        "left_knee_pitch_link", "right_knee_pitch_link",
                        "left_ankle_roll_link", "right_ankle_roll_link"
                    ],
                    preserve_order=True),
                "target_width": 0.24,
                "std": 0.13,
            }
        )

        self.episode_length_s = 40.0
        self.commands.base_velocity.resampling_time_range = (8.0, 12.0)



