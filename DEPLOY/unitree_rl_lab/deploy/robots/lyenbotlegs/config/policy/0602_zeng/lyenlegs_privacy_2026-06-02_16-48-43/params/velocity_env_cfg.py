from isaaclab.managers import RewardTermCfg as RewTerm, \
                              SceneEntityCfg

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
        self.rewards.cam_damping = None
        self.rewards.cam_tracking = None

@configclass
class RobotPlayEnvCfg(RobotEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = 32
        self.scene.terrain.terrain_generator.num_rows = 2
        self.scene.terrain.terrain_generator.num_cols = 10
        self.commands.base_velocity.ranges = self.commands.base_velocity.limit_ranges

@configclass
class ExtAdaptiveEnvCfg(RobotEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.rewards.feet_clearance = RewTerm(
                func=mdp.foot_clearance_ext_vel_adaptive,
                 weight=1,
                 params={
                    "std": 0.03,
                    "tanh_mult": 4.0,
                    "std_max": 0.05,
                    "tanh_mult_min": 2,
                    "target_height": 0.075,
                    "command_name": "base_velocity",
                    "asset_cfg": SceneEntityCfg("robot", body_names=["left_foot_contact_point", "right_foot_contact_point"]),
                },
            )

@configclass
class ExtPrivacyEnvCfg(ExtAdaptiveEnvCfg):
    observations: obs_cfg.ObsPrivateCfg = obs_cfg.ObsPrivateCfg()
    def __post_init__(self):
        super().__post_init__()

        self.rewards.torso_angular_momentum_yaw = RewTerm(
            func=mdp.torso_angular_momentum_l2,
            weight=-0.3,
            params={
                "axis": "z",
                "std": 1.0,
                "asset_cfg": SceneEntityCfg("robot", body_names=["torso"]),
            },
        )

        self.rewards.feet_clearance.params["tanh_mult"] = 3.5
        self.rewards.feet_clearance.params["target_height"] = 0.06

        self.rewards.action_rate.weight = -0.15
        self.rewards.joint_deviation_waists.weight = -0.3
        self.rewards.joint_deviation_waists.params["std"] = 0.8
        self.rewards.joint_deviation_roll.weight = -1.2
        self.rewards.joint_deviation_roll.params["std"] = 0.6
        self.rewards.joint_deviation_ar.weight = -1.5
        self.rewards.joint_deviation_ar.params["std"] = 0.4
        self.rewards.joint_deviation_ap.weight = -0.5
        self.rewards.joint_deviation_ap.params["std"] = 0.7
        self.rewards.flat_orientation_l2.weight = -20
        self.rewards.base_height.weight = -30

@configclass
class RobotPrivacyEnvCfg(RobotPlayEnvCfg):
    observations: obs_cfg.ObsPrivateCfg = obs_cfg.ObsPrivateCfg()


@configclass
class ExtNoCamEnvCfg(ExtAdaptiveEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.rewards.cam_tracking = None
        self.rewards.cam_damping = None

@configclass
class ExtAngzEnvCfg(ExtAdaptiveEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.rewards.cam_tracking = None
        self.rewards.cam_damping = None
        self.rewards.base_ang_vel_z = RewTerm(func=mdp.ang_vel_z_l2, weight=-0.05)


@configclass
class ExtEnvCfg(RobotEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.rewards.feet_clearance = RewTerm(
                func=mdp.foot_clearance_ext,
                weight=0.45,
                params={
                    "std": 0.03,
                    "tanh_mult": 3.5,
                    "target_height": 0.06,
                    "command_name": "base_velocity",
                    "asset_cfg": SceneEntityCfg("robot", body_names=["left_foot_contact_point", "right_foot_contact_point"]),
                },
            )


@configclass
class BezierEnvCfg(RobotEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.rewards.feet_clearance = RewTerm(
            func=mdp.foot_clearance_bezier,
            weight=0.55,
            params={
                "std": 0.03,
                "target_height": 0.05,
                "control_points": [(0.0, 0.0), (0.2, 1.33), (0.75, 1.33), (1.0, 0.0)],
                "command_name": "base_velocity",
                "asset_cfg": SceneEntityCfg("robot", body_names=["left_foot_contact_point", "right_foot_contact_point"]),
            },
        )
