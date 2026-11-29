"""Swarm manager: connect to the drones, run the pre-flight checks, stream
telemetry into the state server and send commands, all over ONE Crazyradio.

SwarmBackend is the interface the mission loop uses. CrazyflieSwarm implements
it with cflib for the real drones; sim/sim_swarm.py implements the same interface
for virtual drones. Planner, CBF and safety code never know which one is used.

Command path for the real drones:
  takeoff / land     -> onboard high-level commander (smooth, runs on the drone)
  formation flight   -> low-level position setpoints streamed at 20 Hz to every
                        drone (send_position_setpoint), tracked by the onboard
                        position controller using the onboard EKF estimate
  land after setpoints -> send_notify_setpoint_stop() hands control back to the
                        high-level commander, then land()
"""
import math
import threading
import time

import numpy as np
from cflib.crazyflie.log import LogConfig

from config import arena, drones
from scripts import cf_common as dc
from scripts.swarm_check import close_all, connect_all


class SwarmBackend:
    """Interface shared by the real swarm and the simulator."""
    is_real = False
    names = []
    starts = {}            # name -> (x, y, z) on the ground, filled by preflight()

    def now(self):
        raise NotImplementedError

    def wait(self, seconds):
        raise NotImplementedError

    def connect(self, names):
        """Returns {name: error text} for drones that did not connect."""
        raise NotImplementedError

    def preflight(self):
        """Returns {name: None if ready, else the reason}. Sets self.starts."""
        raise NotImplementedError

    def start_telemetry(self, state):
        raise NotImplementedError

    def arm(self, names):
        raise NotImplementedError

    def takeoff(self, names, height, duration):
        raise NotImplementedError

    def send_setpoints(self, refs):
        """refs: {name: (x, y, z)} position setpoints."""
        raise NotImplementedError

    def land(self, names, duration):
        raise NotImplementedError

    def emergency_stop(self, names):
        raise NotImplementedError

    def set_leds(self, modes):
        """modes: {name: 'quiet' | 'fault' | 'normal' | 'show'}. Optional, purely a visual aid."""

    def close(self):
        pass


def bs_count(d):
    """Number of Lighthouse base stations the drone is using (from its bitmask), or None."""
    mask = d.get('lighthouse.bsActive')
    return None if mask is None else bin(int(mask)).count('1')


def parallel(func, items):
    """func(item) for every item in its own thread. Returns {item: result}."""
    results = {}

    def run(i):
        try:
            results[i] = func(i)
        except Exception as e:  # report it as a failed check instead of crashing all
            results[i] = f'error: {e}'
    threads = [threading.Thread(target=run, args=(i,), daemon=True) for i in items]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    return results


class CrazyflieSwarm(SwarmBackend):
    is_real = True

    def __init__(self):
        self.links = {}
        self.names = []
        self.starts = {}
        self._confs = []
        self._led_modes = {}
        self._t0 = time.monotonic()

    def now(self):
        return time.monotonic() - self._t0

    def wait(self, seconds):
        if seconds > 0:
            time.sleep(seconds)

    # ---- connect and check -------------------------------------------------------
    def connect(self, names):
        import cflib.crtp
        cflib.crtp.init_drivers()
        self.links, errors = connect_all({n: drones.URIS[n] for n in names})
        self.names = [n for n in names if n in self.links]
        return {n: errors.get(n, 'timeout') for n in names if n not in self.links}

    def _check_one(self, name):
        scf = self.links[name]
        cf = scf.cf
        if not (dc.has_param(cf, 'deck.bcLighthouse4') and int(cf.param.get_value('deck.bcLighthouse4')) == 1):
            return 'no Lighthouse deck'
        vbat = dc.battery_voltage(scf)
        if getattr(arena, 'BATTERY_CHECKS', True) and (vbat is None or vbat < arena.VBAT_TAKEOFF_MIN):
            return f'battery low ({vbat} V, need {arena.VBAT_TAKEOFF_MIN} V)'
        active = dc.lighthouse_status(scf)['active']
        if len(active) < arena.MIN_BASE_STATIONS:
            return f'uses base stations {active}, need {arena.MIN_BASE_STATIONS} (geometry written?)'
        if not dc.reset_and_wait_for_estimator(scf, still_cm=arena.SETTLE_STILL_CM):
            return 'position estimate not settled'
        x, y, z = dc.current_position(scf)
        lo, hi = arena.fence_min(), arena.fence_max()
        if any(map(math.isnan, (x, y, z))) or abs(z) > 0.3 or not (lo[0] < x < hi[0] and lo[1] < y < hi[1]):
            return f'start position ({x:+.2f}, {y:+.2f}, {z:+.2f}) is not on the floor inside the geofence'
        self.starts[name] = (x, y, z)
        return None

    def preflight(self):
        return parallel(self._check_one, self.names)

    # ---- telemetry -----------------------------------------------------------------
    def start_telemetry(self, state):
        for name in self.names:
            cf = self.links[name].cf
            cf.link_statistics.link_quality_updated.add_callback(
                lambda q, n=name: state.update_link(n, link_quality=q))
            cf.connection_lost.add_callback(lambda uri, msg, n=name: state.update_link(n, connected=False))
            has_bs = dc.has_log(cf, 'lighthouse.bsActive')
            if dc.has_log(cf, 'stateEstimateZ.x'):
                # One packet per sample: positions in mm, velocities in mm/s (int16) + battery.
                conf = LogConfig(name='state', period_in_ms=arena.TELEMETRY_PERIOD_MS)
                for v in ('x', 'y', 'z', 'vx', 'vy', 'vz'):
                    conf.add_variable(f'stateEstimateZ.{v}', 'int16_t')
                conf.add_variable('pm.vbat', 'float')
                if has_bs:
                    conf.add_variable('lighthouse.bsActive', 'uint16_t')
                conf.data_received_cb.add_callback(
                    lambda ts, d, _, n=name: state.update(
                        n, pos=[d[f'stateEstimateZ.{k}'] / 1000 for k in 'xyz'],
                        vel=[d[f'stateEstimateZ.v{k}'] / 1000 for k in 'xyz'], vbat=d['pm.vbat'],
                        n_bs=bs_count(d)))
                confs = [conf]
            else:
                # Older firmware: floats do not fit in one 26 byte packet, use two blocks.
                pos = LogConfig(name='pos', period_in_ms=arena.TELEMETRY_PERIOD_MS)
                for v in ('x', 'y', 'z'):
                    pos.add_variable(f'stateEstimate.{v}', 'float')
                pos.add_variable('pm.vbat', 'float')
                if has_bs:
                    pos.add_variable('lighthouse.bsActive', 'uint16_t')
                pos.data_received_cb.add_callback(
                    lambda ts, d, _, n=name: state.update(
                        n, pos=[d[f'stateEstimate.{k}'] for k in 'xyz'], vbat=d['pm.vbat'], n_bs=bs_count(d)))
                vel = LogConfig(name='vel', period_in_ms=arena.TELEMETRY_PERIOD_MS)
                for v in ('vx', 'vy', 'vz'):
                    vel.add_variable(f'stateEstimate.{v}', 'float')
                vel.data_received_cb.add_callback(
                    lambda ts, d, _, n=name: state.update(n, vel=[d[f'stateEstimate.v{k}'] for k in 'xyz']))
                confs = [pos, vel]
            for c in confs:
                cf.log.add_config(c)
                c.start()
                self._confs.append(c)

    # ---- commands ------------------------------------------------------------------
    def arm(self, names):
        for n in names:
            cf = self.links[n].cf
            if dc.has_param(cf, 'commander.enHighLevel'):
                cf.param.set_value('commander.enHighLevel', '1')
            cf.supervisor.send_arming_request(True)

    def takeoff(self, names, height, duration):
        for n in names:
            self.links[n].cf.high_level_commander.takeoff(self.starts[n][2] + height, duration,
                                                          yaw=arena.NOSE_YAW_RAD)

    def send_setpoints(self, refs):
        for n, (x, y, z) in refs.items():
            self.links[n].cf.commander.send_position_setpoint(float(x), float(y), float(z), arena.NOSE_YAW_DEG)

    def land(self, names, duration):
        for n in names:
            cf = self.links[n].cf
            try:
                cf.commander.send_notify_setpoint_stop()
                cf.high_level_commander.land(self.starts[n][2], duration, yaw=arena.NOSE_YAW_RAD)
            except Exception:
                pass                     # a lost link must not stop the others from landing

    def emergency_stop(self, names):
        for n in names:
            try:
                self.links[n].cf.supervisor.send_emergency_stop()
            except Exception:
                pass

    def set_leds(self, modes):
        values = {'quiet': arena.LED_QUIET, 'fault': arena.LED_FAULT, 'normal': arena.LED_NORMAL,
                  'show': arena.LED_SHOW}
        for n, mode in modes.items():
            try:
                cf = self.links[n].cf
                if dc.has_param(cf, 'led.bitmask'):
                    cf.param.set_value('led.bitmask', str(values[mode]))
                    self._led_modes[n] = mode
            except Exception:
                pass                     # an LED must never get in the way of anything else

    def close(self):
        # A fault light stays on after the run, so you can see which drone it was.
        self.set_leds({n: 'normal' for n in self.names if self._led_modes.get(n) == 'quiet'})
        for c in self._confs:
            try:
                c.stop()
            except Exception:
                pass
        for n in self.names:
            try:
                cf = self.links[n].cf
                cf.high_level_commander.stop()
                cf.supervisor.send_arming_request(False)
            except Exception:
                pass
        time.sleep(0.2)
        close_all(self.links)


class GroundOnly(SwarmBackend):
    """Ground test wrapper (week 2): real connection, checks and telemetry, but every
    command that could spin a motor is swallowed and only counted. The whole ground
    station (planner, CBF, safety monitor, fault injection, logging) runs on the real
    radio while the drones sit on the floor or are carried by hand."""
    ground = True

    def __init__(self, backend):
        self.inner = backend
        self.is_real = backend.is_real
        self.swallowed = {'arm': 0, 'takeoff': 0, 'setpoints': 0, 'land': 0, 'emergency_stop': 0}

    names = property(lambda self: self.inner.names)
    starts = property(lambda self: self.inner.starts)

    def now(self):
        return self.inner.now()

    def wait(self, seconds):
        self.inner.wait(seconds)

    def connect(self, names):
        return self.inner.connect(names)

    def preflight(self):
        return self.inner.preflight()

    def start_telemetry(self, state):
        self.inner.start_telemetry(state)

    def arm(self, names):
        self.swallowed['arm'] += 1

    def takeoff(self, names, height, duration):
        self.swallowed['takeoff'] += 1

    def send_setpoints(self, refs):
        self.swallowed['setpoints'] += 1

    def land(self, names, duration):
        self.swallowed['land'] += 1

    def emergency_stop(self, names):
        self.swallowed['emergency_stop'] += 1

    def set_leds(self, modes):
        self.inner.set_leds(modes)       # LEDs cannot spin a motor, so these do go out

    def close(self):
        self.inner.close()


def start_layout(n, spacing=1.0):
    """Default ground spots for n drones (simulator): a row along y, `spacing` apart,
    squeezed (down to MIN_START_SPACING) to fit inside the geofence."""
    lo, hi = arena.fence_min(), arena.fence_max()
    if n > 1:
        spacing = max(arena.MIN_START_SPACING, min(spacing, (hi[1] - lo[1] - 0.4) / (n - 1)))
    ys = np.linspace(-(n - 1) / 2, (n - 1) / 2, n) * spacing
    x = max(-1.0, lo[0] + 0.3)
    return [(x, float(y), 0.0) for y in ys]
