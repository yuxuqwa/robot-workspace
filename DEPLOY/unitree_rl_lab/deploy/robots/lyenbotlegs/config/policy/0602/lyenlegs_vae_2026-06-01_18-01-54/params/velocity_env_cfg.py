from .. import velocity_env_cfg
from .. import obs_cfg
from isaaclab.utils import configclass

@configclass
class VAEEnvCfg(velocity_env_cfg.ExtAdaptiveEnvCfg):
    observations = obs_cfg.ObsPrivateCfg()

@configclass
class VAEPlayEnvCfg(velocity_env_cfg.RobotPlayEnvCfg):
    observations = obs_cfg.ObsPrivateCfg()
