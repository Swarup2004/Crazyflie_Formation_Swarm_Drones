"""Failure injection for test ladder step 6 and the failsafe metric (Section 5).

Spec format: KIND:DRONE@SECONDS, for example  link:cf2@25  (seconds after the
run starts).

Simulator: the fault is physical (sim/sim_swarm.py): the radio link really
drops, the battery really reads low, the drone really flies away (ignores its
setpoints), the estimate really jumps.

Real drones: nothing is done to the drone itself. The fault is injected in the
telemetry at the ground station, so the safety monitor sees exactly what it
would see in a real failure, and the response (land all) is tested safely:
  link     telemetry from the drone is ignored    -> link timeout
  battery  the drone's battery reads 3.0 V         -> low battery
  flyaway  its reported position slides +x at 0.5 m/s (as if it ignored commands)
  jump     its reported position jumps 0.5 m once
  lighthouse  it reports 0 base stations in use
"""
import numpy as np

KINDS = ('link', 'battery', 'flyaway', 'jump', 'lighthouse')


def parse(spec):
    try:
        kind, rest = spec.split(':')
        drone, at = rest.split('@')
        at = float(at)
    except ValueError:
        raise ValueError(f'bad fault "{spec}", use KIND:DRONE@SECONDS, e.g. link:cf2@25')
    if kind not in KINDS:
        raise ValueError(f'unknown fault kind {kind}, choose from {KINDS}')
    return kind, drone, at


class TelemetryFaults:
    """Wraps StateServer.update so faults can be injected in the telemetry."""

    def __init__(self, state, clock, faults, t0):
        self.faults = [(k, d, t0 + at) for k, d, at in faults]
        self._update = state.update
        self.clock = clock
        state.update = self.update

    def update(self, name, pos=None, vel=None, vbat=None, n_bs=None):
        now = self.clock()
        for kind, drone, at in self.faults:
            if drone != name or now < at:
                continue
            if kind == 'link':
                return
            if kind == 'battery' and vbat is not None:
                vbat = 3.0
            if kind == 'flyaway' and pos is not None:
                pos = np.asarray(pos) + [0.5 * (now - at), 0.0, 0.0]
            if kind == 'jump' and pos is not None:
                pos = np.asarray(pos) + [0.5, 0.0, 0.0]
            if kind == 'lighthouse':
                n_bs = 0
        self._update(name, pos=pos, vel=vel, vbat=vbat, n_bs=n_bs)
