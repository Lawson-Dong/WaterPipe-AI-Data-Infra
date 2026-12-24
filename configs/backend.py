"""Clock, contact and solver settings. The two engines use different contact tests."""

from dataclasses import dataclass

CONTROL = "pd_joint_delta_pos"  # The only implemented controller contract
CONTROL_HZ = 20
MANISKILL_SIMULATION_HZ = 100
MUJOCO_SIMULATION_HZ = 500


@dataclass(frozen=True)
class Clock:
    simulation_hz: int
    control_hz: int = CONTROL_HZ

    def __post_init__(self):
        if (type(self.simulation_hz) is not int or type(self.control_hz) is not int
                or min(self.simulation_hz, self.control_hz) <= 0
                or self.simulation_hz % self.control_hz):
            raise ValueError("Invalid control clock. Expected a positive integer number of substeps")


MANISKILL_CLOCK = Clock(MANISKILL_SIMULATION_HZ)
MUJOCO_CLOCK = Clock(MUJOCO_SIMULATION_HZ)
STILL_LINEAR_M_S = .01
STILL_ANGULAR_RAD_S = .1

MS_TABLE_FORCE_N = .01
MS_FINGER_FORCE_N = .5
MS_MIN_NORMAL_COS = .087155743  # 85 degree opening-axis test
MS_THREADS = 1
MS_POSITION_ITERATIONS = 15
MS_VELOCITY_ITERATIONS = 1
MS_UR5_SCENE_STEPS = 500  # Gym registration fallback only. CLI passes the actual horizon.
MS_GRAVITY_M_S2 = (0., 0., -9.81)
MS_QPOS_NOISE_RAD = 0.0

MJ_CONTACT_FORCE_N = .01
MJ_GRAVITY_M_S2 = (0., 0., -9.81)
MJ_CONE = "elliptic"
MJ_IMPRATIO = 10
MJ_INTEGRATOR = "implicitfast"
MJ_ITERATIONS = 60
MJ_TOLERANCE = 1e-10
MJ_SOLREF = (.005, 1.)
MJ_SOLIMP = (.95, .99, .001)
