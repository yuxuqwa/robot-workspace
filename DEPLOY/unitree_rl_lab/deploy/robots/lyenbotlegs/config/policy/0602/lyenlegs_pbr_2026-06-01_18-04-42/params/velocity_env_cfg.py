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

@configclass
class RobotEnvCfg(velocity_env_cfg.VAEEnvCfg):
    rewards: RewardsCfg = RewardsCfg()
