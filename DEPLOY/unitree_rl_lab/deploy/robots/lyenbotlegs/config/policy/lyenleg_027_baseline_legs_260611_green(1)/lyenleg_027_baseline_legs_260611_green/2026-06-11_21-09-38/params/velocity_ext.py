from . import velocity_env_cfg
from isaaclab.utils import configclass
from unitree_rl_lab.tasks.locomotionv2.mdp import rewards_ext
from unitree_rl_lab.tasks.locomotionv2.mdp import commands
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg


from isaaclab.envs.mdp import rewards as mdp_rewards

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

from unitree_rl_lab.assets.robots.lyenbot_48_knee3 import LYENBOT_CFG as ROBOT48NEW_CFG
from unitree_rl_lab.tasks.locomotion import mdp
from isaaclab.managers import RewardTermCfg as RewTerm

@configclass
class RewardsCfg(velocity_env_cfg.RewardsCfg):
    joint_deviation_arms = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.5,  #-0.1,
        params={
            "asset_cfg": SceneEntityCfg(
                "robot",
                joint_names=[
                    ".*_shoulder_.*",
                    ".*_elbow_.*",
                ],
            )
        },
    )




@configclass
class Robot48New3EnvCfg(Robot48Env4Cfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = ROBOT48NEW_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.rewards.feet_width = RewTerm(
                func=rewards_ext.reward_feet_width,
                weight=0.3,
                params={
                    "asset_cfg":
                        SceneEntityCfg("robot", body_names=[
                            "left_knee_pitch_link",
                            "right_knee_pitch_link",
                            "left_ankle_roll_link",
                            "right_ankle_roll_link"],
                            preserve_order=True),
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

        self.actions.JointPositionAction.scale = 0.16

        # Base height 根据 URDF 实际高度微调
        self.rewards.base_height.weight = -13.0
        self.rewards.base_height.params["target_height"] = 0.87   # URDF torso 位置建议值

        self.rewards.flat_orientation_l2.weight = -7.0
        self.rewards.base_angular_velocity.weight = -0.15
        self.rewards.base_linear_velocity.weight = -2.2

        # 抬脚保持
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

        # ==================== Play 时建议的参数 ====================
        self.episode_length_s = 30.0          # Play 时可以更长，便于观察

        # 速度指令 - 与 Training 保持一致（保守）
        self.commands.base_velocity.ranges = commands.CommandWithPhaseCfg.Ranges(
            lin_vel_x=(-0.35, 0.35),
            lin_vel_y=(-0.18, 0.18),
            ang_vel_z=(-0.5, 0.5)
        )

        # 动作幅度 - 与 Training 一致
        self.actions.JointPositionAction.scale = 0.16

        # 抬脚参数 - 与 Training 一致
        self.rewards.reward_feet_clearance.func = rewards_ext.reward_foot_clearance
        self.rewards.penalize_feet_clearance.func = rewards_ext.penalize_foot_clearance
        self.rewards.reward_feet_clearance.weight = 0.70
        self.rewards.penalize_feet_clearance.weight = -0.28
        self.rewards.reward_feet_clearance.params["target_height"] = 0.065
        self.rewards.penalize_feet_clearance.params["target_height"] = 0.065

        # 其他重要同步项
        self.rewards.feet_width.weight = 0.4
        self.rewards.feet_width.params["target_width"] = 0.24
        self.rewards.action_rate.weight = -0.06


