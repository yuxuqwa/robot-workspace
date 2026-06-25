from isaaclab.managers import RewardTermCfg as RewTerm, \
                              SceneEntityCfg, \
                              CurriculumTermCfg as CurrTerm

from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.utils import configclass
from tasks.locomotion import mdp
from tasks.locomotion.robots.lyenlegs import common
from . import event_cfg, mdps_cfg, obs_cfg, scene_cfg
from . import rewards_cfg


@configclass
class RobotEnvCfg(ManagerBasedRLEnvCfg):
    """Configuration for the locomotion velocity-tracking environment."""

    # Scene settings
    scene: scene_cfg.RobotSceneCfg = scene_cfg.RobotSceneCfg(num_envs=4096, env_spacing=2.5)
    # Basic settings
    observations: obs_cfg.ObservationsCfg = obs_cfg.ObservationsCfg()
    actions: mdps_cfg.ActionsCfg = mdps_cfg.ActionsCfg()
    commands: mdps_cfg.CommandsCfg = mdps_cfg.CommandsCfg()
    # MDP settings
    rewards: rewards_cfg.RewardsCfg = rewards_cfg.RewardsCfg()
    terminations: mdps_cfg.TerminationsCfg = mdps_cfg.TerminationsCfg()
    events: event_cfg.EventCfg = event_cfg.EventCfg()
    curriculum: mdps_cfg.CurriculumCfg = mdps_cfg.CurriculumCfg()

    def __post_init__(self):
        """Post initialization."""
        # general settings
        self.decimation = 4
        self.episode_length_s = 20.0
        # simulation settings
        self.sim.dt = 0.005
        self.sim.render_interval = self.decimation
        self.sim.physics_material = self.scene.terrain.physics_material
        self.sim.physx.gpu_max_rigid_patch_count = 10 * 2**15

        # update sensor update periods
        # we tick all the sensors based on the smallest update period (physics update period)
        self.scene.contact_forces.update_period = self.sim.dt
        self.scene.height_scanner.update_period = self.decimation * self.sim.dt

        # check if terrain levels curriculum is enabled - if so, enable curriculum for terrain generator
        # this generates terrains with increasing difficulty and is useful for training
        if getattr(self.curriculum, "terrain_levels", None) is not None:
            if self.scene.terrain.terrain_generator is not None:
                self.scene.terrain.terrain_generator.curriculum = True
        else:
            if self.scene.terrain.terrain_generator is not None:
                self.scene.terrain.terrain_generator.curriculum = False

        self.curriculum.action_rate_levels.params["max_weight"] = self.rewards.action_rate.weight

        self.rewards.joint_pitch_zero = None
        self.rewards.joint_hip_sign = None
        self.rewards.joint_knee_sign = None
        self.rewards.knee_stand = None
        self.rewards.feet_pos_sign = None
        self.rewards.feet_height_sign = None

@configclass
class CAMEnvCfg(RobotEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.rewards.feet_clearance = RewTerm(
                func=mdp.foot_clearance_ext,
                 weight=2.3, # 1,
                 params={
                    "std": 0.03,
                    "tanh_mult": 2.8,
                    "target_height": 0.05,
                    "command_name": "base_velocity",
                    "gate_base": 0.1, # 0.3,
                    "asset_cfg": SceneEntityCfg("robot", body_names=["left_foot_contact_point", "right_foot_contact_point"]),
                },
            )

        # 简化版：基于轨道角动量 L = r × p
        self.rewards.torso_angular_momentum = RewTerm(
            func=mdp.torso_angular_momentum_compensate_leg,
            weight=1.2,  # 适中权重
            params={
                "std": 0.6,  # std 会被平方，实际除数为 1.0，避免过度敏感
                "torso_cfg": SceneEntityCfg("robot", body_names=["torso"]),
                "left_leg_cfg": SceneEntityCfg("robot", body_names=[
                    "left_hip_yaw_link", "left_knee_pitch_link", "left_ankle_pitch_link"
                ]),
                "right_leg_cfg": SceneEntityCfg("robot", body_names=[
                    "right_hip_yaw_link", "right_knee_pitch_link", "right_ankle_pitch_link"
                ]),
            },
        )

        # 惩罚支撑足绕z轴的滑动角速度 —— 直接防扭脚
        self.rewards.foot_slide_ang = RewTerm(
            func=mdp.reward_foot_slide_ang,
            weight=0.6,
            params={
                "std": 0.15,
                "command_name": "base_velocity",
                "penalty_scale": 0.25,
                "sensor_cfg": SceneEntityCfg("contact_forces", body_names=[".*ankle_roll.*"]),
                "asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle_roll.*"]),
            },
        )

        self.rewards.track_lin_vel_xy.params["std"] = 0.45
        self.rewards.track_ang_vel_z.params["std"] = 0.5

        self.rewards.gait.weight = 0.5

        self.rewards.cam_damping.weight = 0.0001  # 从 2.0e-05 增加到 0.0003（适中增加）
        self.rewards.cam_tracking.weight = 1.5  # 增加权重，引导 torso 通过旋转调节 CAM_z

        self.rewards.feet_too_near.weight = 0.40
        self.rewards.knee_too_near.weight = 0.28
        self.rewards.base_angular_velocity.weight= -1 # -0.5
        self.rewards.joint_deviation_roll.weight=-1.5
        self.rewards.joint_deviation_roll.params["std"] = 0.35

        self.rewards.feet_slide.weight=-0.5

        # self.rewards.joint_deviation_ar.weight = -1.2
        # self.rewards.joint_deviation_ar.params["std"] = 0.2 # 0.25
        # self.rewards.joint_deviation_ap.weight = -0.75
        # self.rewards.joint_deviation_ap.params["std"] = 0.3

        self.rewards.joint_acc.weight = -5e-7  # -3.5e-7
        # self.rewards.feet_orientation.weight = 1.5

        # self.rewards.joint_deviation_waists.weight = -0.8 # -0.5
        self.rewards.joint_deviation_waists.params["std"] = 0.3

        self.rewards.action_rate.weight = -0.15 # -0.15
        self.curriculum.action_rate_levels.params["max_weight"] = -0.15 # -0.15

        self.rewards.feet_forces.weight = -0.035


@configclass
class CAMAdaptiveEnvCfg(CAMEnvCfg):
    def __post_init__(self):
        super().__post_init__()

        self.rewards.feet_clearance = RewTerm(
                func=mdp.foot_clearance_ext_vel_adaptive,
                 weight=1,
                 params={
                    "std": 0.03,
                    "tanh_mult": 2.8, # 3.2, # 3.5, # 4.0,
                    "std_max": 0.05,
                    "tanh_mult_min": 2,
                    "target_height": 0.055, # 0.06, # 0.075,
                    "command_name": "base_velocity",
                    # "gate_base": 0.25, # 0.3,
                    "gate_base": 0.1, # 0.3,
                    "asset_cfg": SceneEntityCfg("robot", body_names=["left_foot_contact_point", "right_foot_contact_point"]),
                },
            )

        self.rewards.track_lin_vel_xy.weight *= 1.5
        self.rewards.track_ang_vel_z.weight *= 1.5

        self.rewards.cam_tracking.weight = 1.25
