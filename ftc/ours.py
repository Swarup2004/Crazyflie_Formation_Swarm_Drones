"""Our lab's drones, as a training and test condition for the fault-tolerant controller.

The original model (ftc/original/) was trained on a bare 27 g Crazyflie with exact parameters.
Our Crazyflies carry a Lighthouse deck and differ from each other (cf1 draws far more current
than the rest, see LAB_STATE.md), so we randomise mass up to +33 % (27 to 36 g), inertia up to
+25 % and the thrust coefficient by +/-8 %. The motors are the limit, so a heavier drone has
less thrust margin. Faults: one motor at lambda 0.6 to 1.0 (RPM multiplier, so up to 64 %
thrust loss), injected in mid-flight.
"""
import copy

from ftc.config import CURRICULUM

OUR_DRONES = copy.deepcopy(CURRICULUM[3])
OUR_DRONES.update(name='our_drones', fault_range=(0.6, 1.0), domain_rand=True,
                  mass_range=(1.0, 1.33), inertia_range=(1.0, 1.25), kf_range=(0.92, 1.08))

ORIGINAL_TEST = copy.deepcopy(CURRICULUM[3])          # the original paper's test condition


def level(fault_range=None, domain_rand=True):
    """A test condition: our drones, with a chosen fault range."""
    cfg = copy.deepcopy(OUR_DRONES)
    cfg['domain_rand'] = domain_rand
    if fault_range is not None:
        cfg['fault_range'] = fault_range
    return cfg


# For RL on top of the fault-aware PID (ftc/ft_pid.py), which survives harder faults: train down to lambda 0.5.
FA_DRONES = copy.deepcopy(OUR_DRONES)
FA_DRONES.update(name='fault_aware', fault_range=(0.5, 1.0))
