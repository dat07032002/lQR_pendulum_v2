"""Independent classical-control tools for the moving-board Furuta pendulum."""

from .sim import FurutaSim, FurutaState, wrap_to_pi
from .characterized_io import CharacterizedIO, CharacterizedIOConfig
from .model import DiscreteModel, balance_state, identify_upright_model
from .energy_shaping import EnergyShapingConfig, EnergyShapingController
from .mpc import LinearMPC, MPCConfig, MPCResult
from .hybrid import ControlMode, HybridConfig, HybridController, HybridOutput
from .lqr import (
    EquilibriumPlannerConfig,
    EquilibriumReference,
    GravityEquilibriumPlanner,
    LQRConfig,
    LQROutput,
    MovingBoardLQR,
    board_rotation,
)
from .hybrid_lqr import (
    HybridLQRConfig,
    HybridLQRController,
    HybridLQROutput,
    LQRMode,
    make_hanging_start_lqr_controller,
)

__all__ = [
    "ControlMode",
    "CharacterizedIO",
    "CharacterizedIOConfig",
    "DiscreteModel",
    "EnergyShapingConfig",
    "EnergyShapingController",
    "FurutaSim",
    "FurutaState",
    "HybridConfig",
    "HybridController",
    "HybridOutput",
    "HybridLQRConfig",
    "HybridLQRController",
    "HybridLQROutput",
    "LQRMode",
    "make_hanging_start_lqr_controller",
    "EquilibriumPlannerConfig",
    "EquilibriumReference",
    "GravityEquilibriumPlanner",
    "LQRConfig",
    "LQROutput",
    "MovingBoardLQR",
    "LinearMPC",
    "MPCConfig",
    "MPCResult",
    "balance_state",
    "board_rotation",
    "identify_upright_model",
    "wrap_to_pi",
]
