from isaaclab.utils import configclass
from isaaclab.managers import RewardTermCfg as RewTerm, SceneEntityCfg
from tasks.locomotion import mdp

from .. import rewards_cfg
from ..vae import velocity_env_cfg

@configclass
class RewardsCfg(rewards_cfg.RewardsCfg):
    base_angular_acc = RewTerm(func=mdp.PbrsBase, weight=-5e-5,
        params={
            "reward_func": mdp.ang_acc_z_l2,
            "sigma": 1,
            "kwargs": {}
        }
    )
    feet_slide_ang = RewTerm(func=mdp.PbrsBase, weight=0.2,
        params={
            "reward_func": mdp.reward_foot_slide_ang,
            "sigma": 1,

            "kwargs": {
                "std": 0.12,
                "penalty_scale": 0.25,
                "command_name": "base_velocity",
                "asset_cfg": SceneEntityCfg("robot",
                    body_names=["left_ankle_roll_link", "right_ankle_roll_link"],
                    preserve_order=True),
                "sensor_cfg": SceneEntityCfg("contact_forces",
                    body_names=["left_ankle_roll_link", "right_ankle_roll_link"],
                    preserve_order=True),
            }
        }
    )
    # ========== 新增：抑制脚踏地重 ==========

    # 1. 落地速度惩罚：检测脚触地时的向下速度，抑制"跺脚"
    foot_landing_vel = RewTerm(
        func=mdp.foot_landing_velocity,
        weight=-1.5,
        params={
            "asset_cfg": SceneEntityCfg(
                "robot",
                body_names=["left_ankle_roll_link", "right_ankle_roll_link"],
                preserve_order=True
            ),
            "sensor_cfg": SceneEntityCfg(
                "contact_forces",
                body_names=["left_ankle_roll_link", "right_ankle_roll_link"],
                preserve_order=True
            ),
            "command_name": "base_velocity",
            "std": 0.3,
            "max_penalty": 5.0,
        }
    )

    # 2. 冲击力惩罚：检测接触力变化率，抑制突然的大力冲击
    foot_impact = RewTerm(
        func=mdp.foot_impact_force,
        weight=-1.0,
        params={
            "sensor_cfg": SceneEntityCfg(
                "contact_forces",
                body_names=["left_ankle_roll_link", "right_ankle_roll_link"],
                preserve_order=True
            ),
            "command_name": "base_velocity",
            "threshold": 280.0,
            "max_penalty": 5.0,
        }
    )

    # 3. 加强触地力惩罚（覆盖父类，降低阈值）
    feet_forces = RewTerm(
        func=mdp.feet_forces,
        weight=-0.05,
        params={
            "sensor_cfg": SceneEntityCfg(
                "contact_forces",
                body_names=["left_ankle_roll_link", "right_ankle_roll_link"]
            ),
            "threshold": 280,
            "max_over_penalize_forces": 350,
        },
    )

    # 4. 加强关节加速度惩罚（落地冲击会体现为关节加速度）
    joint_acc = RewTerm(func=mdp.joint_acc_l2, weight=-1e-5)

    # 5. 提高抬脚高度目标（让脚抬得更高，减少拖地/砸地）
    feet_clearance = RewTerm(
        func=mdp.foot_clearance_bezier_hybrid,
        weight=1.2,
        params={
            "std": 0.025,
            "tanh_mult": 2.5,
            "target_height": 0.08,
            "command_name": "base_velocity",
            "asset_cfg": SceneEntityCfg(
                "robot",
                body_names=["left_foot_contact_point", "right_foot_contact_point"]
            ),
        },
    )

@configclass
class RobotEnvCfg(velocity_env_cfg.VAEEnvCfg):
    rewards: RewardsCfg = RewardsCfg()
