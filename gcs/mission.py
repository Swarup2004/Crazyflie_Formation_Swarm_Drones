"""Mission runner: the ground station's main loop. The same code flies the
simulator and the real drones (CLAUDE.md rule).

One run:
  connect -> pre-flight checks -> telemetry -> (real drones: operator types yes)
  -> takeoff all -> for every step: plan (assignment + synchronized move),
     fly it at 20 Hz with the CBF filter (or without, for the baseline), hold
  -> land all.

Every control cycle (CONTROL_PERIOD):
  1. snapshot of the global state (state server)
  2. safety monitor on the measured states, E-stop keys   -> land / hover / kill
  3. nominal velocity  u_nom = v_d(t) + K (p_d(t) - r)     (planner)
  4. u = CBF(r, u_nom), or u = u_nom for the baseline     (gcs/planner/cbf.py)
  5. r <- r + u dt, stream r to every drone                (swarm manager)
  6. log one row per drone
"""
import math
import threading
from dataclasses import dataclass

import numpy as np

from config import arena
from gcs.faults import TelemetryFaults
from gcs.planner import make_shape, plan_move
from gcs.planner.cbf import CBFFilter
from gcs.run_log import RunLogger
from gcs.safety import HOVER, SafetyMonitor, min_metric
from gcs.state_server import StateServer

SETTLE_TIME = 3.0          # s after the planned end of a move to wait for arrival
HOVER_BEFORE_LAND = 1.0    # s of hover after a separation breach


class Abort(Exception):
    """The run stopped early (safety, E-stop, operator, failed checks)."""


@dataclass
class Step:
    name: str
    goals: object              # function (names, refs) -> (N, 3) slots
    use_assignment: bool = True
    hold: float = 0.0
    shape: object = None       # Shape, for dynamic slots (rotating square)


# ---- sequences ----------------------------------------------------------------------
def shape_step(name, n, hold, **kw):
    shape = make_shape(name, n, **kw)
    return Step(name, lambda names, refs: shape.positions(0.0), True, hold, shape)


def _shift(dx, which):
    """Move all drones, or the front / back half (by x), dx along x. No reassignment."""
    def goals(names, refs):
        g = refs.copy()
        order = np.argsort(-refs[:, 0])
        half = len(names) // 2
        sel = {'all': range(len(names)), 'front': order[:half], 'back': order[half:]}[which]
        for i in sel:
            g[i, 0] += dx
        return g
    return goals


def _reflect(names, refs):
    """Every drone goes to the point opposite it through the formation centre."""
    c = refs.mean(axis=0)
    return 2 * c - refs


SEQUENCES = ['show', 'demo', 'short', 'hover', 'sync', 'cross']


def build_sequence(kind, n, hold=None):
    hold = arena.HOLD_TIME if hold is None else hold
    if kind == 'hover':
        return [Step('hover', lambda names, refs: refs.copy(), False, hold)]
    if kind == 'show':
        if n == 4:
            return [shape_step(s, n, hold) for s in
                    ('line', 'square', 'diamond', 'tetrahedron', 'rotating_square', 'line')]
        if n == 3:
            # Fits the 2 x 2 m flight box. The vertical triangle is lower and smaller so
            # its top drone stays under the 1.5 m ceiling.
            return [shape_step('line', n, hold, scale=0.8), shape_step('triangle', n, hold),
                    shape_step('vertical_triangle', n, hold, scale=0.8, center=(arena.SHOW_CENTER[0], arena.SHOW_CENTER[1], 0.8)),
                    shape_step('rotating_triangle', n, hold), shape_step('line', n, hold, scale=0.8)]
        return [shape_step('line', n, hold), shape_step('line', n, hold, yaw=math.pi / 2),
                shape_step('line', n, hold)]
    if kind == 'short':
        # Founder's Day, 20 Nov 2026: short and low. Line, then triangle, at 0.8 m instead of
        # 1.2 m, about 25 s in the air. The drones lost lift several times that day after
        # 15 to 45 s at 1.2 m, so this keeps the time and the fall height down.
        low = (arena.SHOW_CENTER[0], arena.SHOW_CENTER[1], 0.8)
        if n == 3:
            return [shape_step('line', n, hold, scale=0.8, center=low), shape_step('triangle', n, hold, center=low)]
        return [shape_step('line', n, hold, center=low)]
    if kind == 'demo' and n == 3:
        # Founder's Day, 20 Nov 2026: the 3-drone show without the vertical triangle. Two of
        # that day's three falls came at a bottom corner of the vertical triangle, under the
        # top drone. Every drone stays at the same height, so none flies under another.
        return [shape_step('line', n, hold, scale=0.8), shape_step('triangle', n, hold),
                shape_step('rotating_triangle', n, hold), shape_step('line', n, hold, scale=0.8)]
    if kind == 'demo':
        kind = 'show'
        return build_sequence(kind, n, hold)
    if kind == 'sync':
        # Test ladder step 5: all move in parallel, then the front and back pairs alternately.
        steps = [shape_step('square' if n == 4 else 'line', n, hold),
                 Step('all forward', _shift(0.5, 'all'), False, 1.0),
                 Step('all back', _shift(-0.5, 'all'), False, 1.0)]
        for _ in range(2):
            steps += [Step('front forward', _shift(0.4, 'front'), False, 1.0),
                      Step('front back', _shift(-0.4, 'front'), False, 1.0),
                      Step('back forward', _shift(0.4, 'back'), False, 1.0),
                      Step('back back', _shift(-0.4, 'back'), False, 1.0)]
        return steps
    if kind == 'cross':
        # Stress test for the CBF: assignment OFF, every drone flies through the centre
        # to the opposite side, at the same height. Without the CBF their paths meet.
        first = shape_step('square' if n == 4 else 'line', n, hold)
        return [first, Step('cross', _reflect, False, 2.0), Step('cross back', _reflect, False, 2.0)]
    raise ValueError(f'unknown sequence {kind}, choose from {SEQUENCES}')


FENCE_CLEARANCE = 0.10    # m, every planned target must be this far inside the geofence


def validate_steps(steps, n, starts=None):
    """Before takeoff. Static shapes must keep every pair outside the keep-out (with the
    CBF margin). With the start spots given, every target of every step must also lie
    inside the geofence, so a sequence that does not fit (for example the 4-drone line
    in the small flight box) is refused on the ground instead of tripping the fence."""
    m = arena.CBF_MARGIN
    for s in steps:
        if s.shape is not None:
            d = s.shape.min_pair_metric(arena.R_XY + m, arena.R_Z + m)
            if d <= 1.0:
                raise Abort(f'shape {s.name} puts two slots too close (ellipsoid distance {d:.2f})')
    if starts is None:
        return
    lo = np.array(arena.fence_min()) + FENCE_CLEARANCE
    hi = np.array(arena.fence_max()) - FENCE_CLEARANCE
    lo[2] = 0.0
    refs = np.array(starts, dtype=float) + np.array([0.0, 0.0, arena.TAKEOFF_HEIGHT])
    names = [f'd{i}' for i in range(len(refs))]
    for s in steps:
        goals = np.array(s.goals(names, refs), dtype=float)
        check = [goals]
        if s.shape is not None and getattr(s.shape, 'rate', 0):
            check += [np.array(s.shape.positions(t)) for t in np.linspace(0.0, 2 * math.pi / s.shape.rate, 24)]
        for g in check:
            bad = np.any((g < lo) | (g > hi), axis=1)
            if bad.any():
                p = np.round(g[np.argmax(bad)], 2).tolist()
                raise Abort(f'step {s.name} sends a drone to {p}, outside the geofence '
                            f'({np.round(lo, 2).tolist()} to {np.round(hi, 2).tolist()}, {FENCE_CLEARANCE} m clearance).'
                            ' Fly fewer drones or a smaller shape (arena.SHOW_SCALE)')
        refs = goals


# ---- the runner -------------------------------------------------------------------------
class Mission:
    def __init__(self, backend, names, use_cbf=True, tag='run', keys=None, confirm=None, out=print,
                 faults=()):
        self.b = backend
        self.ground = getattr(backend, 'ground', False)   # GroundOnly: nothing ever flies
        self.faults = list(faults)          # [(kind, drone, seconds after start)]
        self.requested = list(names)
        self.use_cbf = use_cbf
        self.tag = tag
        self.keys = keys
        self.confirm = confirm
        self.out = out
        self.cbf = CBFFilter()
        self.safety = SafetyMonitor()
        self.log = None
        self.state = None
        self.names = []
        self.refs = None
        self.sp_sent = None            # last setpoints streamed (for the tracking check)
        self.interrupt = threading.Event()   # set: end the current step now (interactive commands)
        self.now_phase, self.now_step, self.now_goals = 'connect', '', None   # read by the 3D viewer
        self.flying = False
        self.landing = False
        self.t_run0 = 0.0
        self.stats = {'ages': [], 'cbf_ms': [], 'cbf_active': 0, 'cbf_fallback': 0, 'cycles': 0,
                      'min_metric': float('inf'), 'min_metric_pair': None, 'events': []}
        self.steps_out = []

    # ---- helpers ------------------------------------------------------------------------
    def now(self):
        return self.b.now()

    def _measured(self, snap):
        return np.array([snap[n].pos for n in self.names])

    def _log_rows(self, snap, phase, step, pd=None, goals=None, u=None, cbf_info=None, metric=None):
        now = self.now()
        true = self.b.true_positions() if hasattr(self.b, 'true_positions') else {}
        for i, n in enumerate(self.names):
            s = snap[n]
            p = s.pos if s.pos is not None else [None] * 3
            v = s.vel if s.vel is not None else [None] * 3
            r = self.refs[i] if self.refs is not None else [None] * 3
            nd = pd[i] if pd is not None else [None] * 3
            g = goals[i] if goals is not None else [None] * 3
            uu = u[i] if u is not None else [None] * 3
            tp = true.get(n, [None] * 3)
            self.log.row(t=now - self.t_run0, phase=phase, step=step, drone=n,
                         x=p[0], y=p[1], z=p[2], vx=v[0], vy=v[1], vz=v[2],
                         ref_x=r[0], ref_y=r[1], ref_z=r[2], nom_x=nd[0], nom_y=nd[1], nom_z=nd[2],
                         goal_x=g[0], goal_y=g[1], goal_z=g[2], u_x=uu[0], u_y=uu[1], u_z=uu[2],
                         vbat=s.vbat, n_bs=s.n_bs, age_ms=s.age(now) * 1000, link_quality=s.link_quality,
                         cbf_active=(cbf_info or {}).get('active'), cbf_ms=(cbf_info or {}).get('solve_ms'),
                         min_metric=metric, true_x=tp[0], true_y=tp[1], true_z=tp[2])

    def _event(self, event_type, **data):
        t = self.now() - self.t_run0
        self.log.event(t, event_type, **data)
        if event_type in ('safety', 'estop', 'kill'):
            self.stats['events'].append({'t': round(t, 3), 'event': event_type, **data})

    # ---- one control cycle ----------------------------------------------------------------
    def tick(self, phase, step, pd=None, vd=None, goals=None, stream=True):
        """One cycle. Returns the measured positions. Raises Abort after a safety stop."""
        t_cycle = self.now()
        self.now_phase, self.now_step, self.now_goals = phase, step, goals
        snap = self.state.snapshot()
        now = self.now()
        ages = [snap[n].age(now) for n in self.names]
        self.stats['ages'].append(max(ages))
        self.stats['cycles'] += 1

        if self.keys is not None and self.keys.kill.is_set():
            self._kill('kill key')
        if self.keys is not None and self.keys.land.is_set() and not self.landing:
            self._event('estop', detail='land key pressed', t_detect=now - self.t_run0)
            self._land_all(reason='E-stop key', t_detect=now)
            raise Abort('E-stop key: landed all')

        meas = np.array([snap[n].pos if snap[n].pos is not None else self.refs[i]
                         for i, n in enumerate(self.names)])
        metric, pair = min_metric(meas, self.names)
        if self.flying and metric < self.stats['min_metric']:
            self.stats['min_metric'], self.stats['min_metric_pair'] = metric, pair

        self._blink(now)
        if not self.landing:
            sp = None
            if stream and self.sp_sent is not None and not self.ground:   # on the ground nothing follows them
                sp = {n: self.sp_sent[i] for i, n in enumerate(self.names)}
            violations = self.safety.check(snap, now, self.names, setpoints=sp)
            if violations:
                self._respond(violations, now)

        u, info = None, None
        lead = np.zeros_like(self.refs) if self.refs is not None else None
        if stream and pd is not None:
            u_nom = vd + arena.TRACK_GAIN * (pd - self.refs)
            if self.use_cbf:
                u, info = self.cbf.filter(self.refs, u_nom)
                self.stats['cbf_ms'].append(info['solve_ms'])
                self.stats['cbf_active'] += int(info['active'])
                self.stats['cbf_fallback'] += int(info['fallback'])
            else:
                u = np.clip(u_nom, -arena.V_MAX, arena.V_MAX)
            self.refs = self.refs + u * arena.CONTROL_PERIOD
            lead = arena.SETPOINT_LEAD * u
        if stream:
            sp = self.refs + lead
            self.b.send_setpoints({n: sp[i] for i, n in enumerate(self.names)})
            self.sp_sent = sp
        self._log_rows(snap, phase, step, pd, goals, u, info, metric)
        self.b.wait(t_cycle + arena.CONTROL_PERIOD - self.now())
        return meas

    # ---- safety responses ----------------------------------------------------------------
    def _respond(self, violations, t_detect):
        for v in violations:
            self.out(f'!! SAFETY: {v.detail} -> {v.action}')
            self._event('safety', kind=v.kind, drones=list(v.drones), value=v.value, detail=v.detail,
                        action=v.action, t_detect=t_detect - self.t_run0)
        if all(v.action == HOVER for v in violations) and self.flying and self.refs is not None:
            t_resp = self.now()
            self._event('hover_all', response_ms=(t_resp - t_detect) * 1000)
            t_end = t_resp + HOVER_BEFORE_LAND
            frozen = self.refs.copy()
            while self.now() < t_end:      # hold the references still, keep streaming
                self.refs = frozen
                self.b.send_setpoints({n: self.refs[i] for i, n in enumerate(self.names)})
                self._log_rows(self.state.snapshot(), 'hover', 'safety hover')
                self.b.wait(arena.CONTROL_PERIOD)
        self._land_all(reason=violations[0].kind, t_detect=t_detect, fault={d for v in violations for d in v.drones})
        raise Abort(f'safety stop: {violations[0].detail}')

    def _blink(self, now):
        """Filming aid: front red LEDs blink while flying (arena.LED_IN_FLIGHT = 'blink')."""
        if not (self.flying and not self.landing and getattr(arena, 'LED_IN_FLIGHT', 'quiet') == 'blink'):
            return
        on = int((now - self.t_run0) / arena.LED_BLINK_HALF_PERIOD) % 2 == 0
        if on != getattr(self, '_blink_on', None):
            self._blink_on = on
            self._leds({n: 'show' if on else 'quiet' for n in self.names})

    def _leds(self, modes):
        """Visual aid only: a failure here must never affect the flight."""
        if not arena.LED_QUIET_IN_FLIGHT:
            return
        try:
            self.b.set_leds(modes)
        except Exception as e:
            self._event('led_error', detail=str(e))

    def _land_all(self, reason, t_detect=None, fault=()):
        if self.landing:
            return
        self.landing = True
        self.now_phase, self.now_step, self.now_goals = 'land', reason, None
        snap = self.state.snapshot()
        top = max((snap[n].pos[2] for n in self.names if snap[n].pos is not None), default=1.0)
        duration = max(2.0, top / arena.LAND_SPEED)
        self.b.land(self.names, duration)
        t_cmd = self.now()
        self._event('land_all', reason=reason, duration=duration,
                    response_ms=None if t_detect is None else (t_cmd - t_detect) * 1000)
        self.out(f'-> land all ({reason})' + ('' if t_detect is None else
                                              f', land command {1000 * (t_cmd - t_detect):.0f} ms after detection'))
        self._leds({n: 'fault' if n in fault else 'normal' for n in self.names})
        t_end = t_cmd + duration + 1.0
        try:
            while self.now() < t_end:
                if self.keys is not None and self.keys.kill.is_set():
                    self._kill('kill key during landing')
                self._log_rows(self.state.snapshot(), 'land', reason)
                self.b.wait(arena.CONTROL_PERIOD)
        except KeyboardInterrupt:
            self._kill('Ctrl+C during landing')
        self.flying = False

    def _kill(self, reason):
        self.b.emergency_stop(self.names)
        self._leds({n: 'normal' for n in self.names})
        self._event('kill', reason=reason)
        self.out(f'!! EMERGENCY STOP: all motors cut ({reason})')
        self.flying = False
        self.landing = True
        raise Abort(reason)

    # ---- phases ----------------------------------------------------------------------------
    def _takeoff(self):
        self._leds({n: 'quiet' for n in self.names})
        self.b.arm(self.names)
        self.b.wait(1.0 if self.b.is_real else 0.1)
        self.out(f'-> take off to {arena.TAKEOFF_HEIGHT:.2f} m')
        self.b.takeoff(self.names, arena.TAKEOFF_HEIGHT, arena.TAKEOFF_TIME)
        self.flying = True
        self._event('takeoff', height=arena.TAKEOFF_HEIGHT)
        self.refs = np.array([self.b.starts[n] for n in self.names]) + [0, 0, arena.TAKEOFF_HEIGHT]
        t_end = self.now() + arena.TAKEOFF_TIME + 0.5
        while self.now() < t_end:
            self.tick('takeoff', 'takeoff', stream=False)    # high-level commander flies it

    def _step(self, step):
        n = len(self.names)
        starts = self.refs.copy()
        slots = np.asarray(step.goals(self.names, starts), dtype=float)
        move, order, info = plan_move(starts, slots, step.use_assignment)
        goals = move.b
        self._event('plan', step=step.name, **info)
        res = {'step': step.name, 'plan_ms': info['plan_ms'], 'duration_planned': move.T,
               'assignment': dict(zip(self.names, map(int, order))), 'max_dist': info['max_dist']}
        # Arrival (FR5): a drone has arrived when it has covered 95 % of its own path
        # (progress along start -> slot) and is within eps_f of the slot. Progress is a
        # fraction, so short and long moves are measured the same way; a fixed distance
        # ball would call a drone with a short move "arrived" far too early.
        # Drones that move less than 5 cm are left out of the spread.
        path = goals - starts
        travel = np.linalg.norm(path, axis=1)
        moving = travel >= 0.05
        arrived = [None] * n
        all_in = None                       # problem statement: all within eps_f
        min_m = float('inf')
        t0 = self.now()
        while True:
            if self.interrupt.is_set():           # a new command: re-plan from where the references are
                break
            t = self.now() - t0
            pd, vd = move.at(t)
            meas = self.tick('move', step.name, pd, vd, goals)
            err = np.linalg.norm(meas - goals, axis=1)
            progress = np.einsum('ij,ij->i', meas - starts, path) / np.maximum(travel ** 2, 1e-9)
            for i in range(n):
                if arrived[i] is None and err[i] < arena.FORMATION_TOL and (not moving[i] or progress[i] >= 0.95):
                    arrived[i] = t
            if all_in is None and np.all(err < arena.FORMATION_TOL):
                all_in = t
            min_m = min(min_m, min_metric(meas, self.names)[0])
            if (t >= move.T and all(a is not None for a in arrived)) or t >= move.T + SETTLE_TIME:
                break
        done = [a for a, m in zip(arrived, moving) if a is not None and m]
        res['arrival'] = dict(zip(self.names, arrived))
        res['all_arrived'] = all(a is not None for a in arrived)
        res['arrival_spread'] = (max(done) - min(done)) if res['all_arrived'] and len(done) >= 2 else None
        res['transition_time'] = all_in

        # hold: formation accuracy (RMS of |p_i - slot_i|) over the hold
        sq, th0 = [], self.now()
        while self.now() - th0 < step.hold and not self.interrupt.is_set():
            th = self.now() - th0
            if step.shape is not None and step.shape.dynamic:
                pd = step.shape.positions(th)[order]
                vd = step.shape.velocities(th)[order]
            else:
                pd, vd = goals, np.zeros_like(goals)
            meas = self.tick('hold', step.name, pd, vd, pd)
            sq.extend(np.sum((meas - pd) ** 2, axis=1).tolist())
            min_m = min(min_m, min_metric(meas, self.names)[0])
        res['hold_rms_m'] = math.sqrt(sum(sq) / len(sq)) if sq else None
        res['min_metric'] = min_m
        self.steps_out.append(res)
        self._event('step_done', **res)
        spread = '--' if res['arrival_spread'] is None else f"{res['arrival_spread']:.2f} s"
        rms = '--' if res['hold_rms_m'] is None else f"{100 * res['hold_rms_m']:.1f} cm"
        self.out(f"   {step.name:<16} plan {info['plan_ms']:5.1f} ms   T {move.T:4.1f} s   "
                 f"arrival spread {spread:>7}   hold RMS {rms:>8}   min ellipsoid dist {min_m:.2f}")

    # ---- run --------------------------------------------------------------------------------
    def run(self, steps):
        self.log = RunLogger(self.tag)
        outcome = 'completed'
        try:
            errors = self.b.connect(self.requested)
            for n, e in errors.items():
                self.out(f'  {n}: not connected ({str(e)[:60]})')
            if errors:
                raise Abort(f'not all drones connected: {sorted(errors)}')
            self._leds({n: 'normal' for n in self.b.names})   # clears a fault light from the last run
            self.out('Pre-flight checks...')
            reasons = self.b.preflight()
            for n in self.b.names:
                self.out(f"  {n}: {'READY' if reasons[n] is None else 'NOT READY - ' + str(reasons[n])}")
            if any(reasons.values()):
                raise Abort('not every drone passed the pre-flight checks')
            self.names = list(self.b.names)
            starts = np.array([self.b.starts[n] for n in self.names])
            for i in range(len(self.names)):
                for j in range(i + 1, len(self.names)):
                    d = float(np.linalg.norm(starts[i, :2] - starts[j, :2]))
                    if d < arena.MIN_START_SPACING:
                        raise Abort(f'{self.names[i]} and {self.names[j]} start only {d:.2f} m apart')
            scripted = isinstance(steps, (list, tuple))   # a generator = commands arriving live
            if scripted:
                validate_steps(steps, len(self.names), starts=starts)

            self.state = StateServer(self.names, self.b.now)
            self.t_run0 = self.now()
            if self.faults:
                if hasattr(self.b, 'inject'):              # simulator: physical faults
                    for kind, drone, at in self.faults:
                        self.b.inject(kind, drone, self.t_run0 + at)
                else:                                      # real drones: faults in the telemetry
                    TelemetryFaults(self.state, self.b.now, self.faults, self.t_run0)
                self._event('faults_planned', faults=self.faults)
            self.b.start_telemetry(self.state)
            self.b.wait(1.0)
            snap = self.state.snapshot()
            silent = [n for n in self.names if snap[n].age(self.now()) > arena.LINK_TIMEOUT]
            if silent:
                raise Abort(f'no telemetry from {silent}')
            self._event('start', names=self.names, use_cbf=self.use_cbf, real=self.b.is_real,
                        steps=[s.name for s in steps] if scripted else 'live commands')

            if self.b.is_real and not self.ground and (self.confirm is None or not self.confirm(self.names)):
                raise Abort('operator did not confirm the flight')

            self._takeoff()
            for step in steps:
                self._step(step)
            self._land_all('sequence finished')
        except Abort as e:
            outcome = f'aborted: {e}'
            self.out(f'\n{outcome}')
        except KeyboardInterrupt:
            outcome = 'aborted: Ctrl+C'
            self.out('\n!! Ctrl+C -> land all (Ctrl+C again = cut motors)')
            if self.flying and not self.landing:
                try:
                    self._land_all('Ctrl+C', t_detect=self.now())
                except Abort:
                    pass
        except BaseException as e:      # any bug: land, do not drop
            outcome = f'aborted: {type(e).__name__}: {e}'
            self.out(f'\n!! {outcome} -> land all')
            if self.flying and not self.landing:
                try:
                    self._land_all('software error', t_detect=self.now())
                except Abort:
                    pass
            raise
        finally:
            summary = self._summary(outcome)
            self.log.summary(summary)
            self.log.close()
            try:
                self.b.close()
            except Exception:
                pass
        return summary

    def _summary(self, outcome):
        ages = np.array(self.stats['ages']) * 1000 if self.stats['ages'] else np.array([np.nan])
        cbf_ms = np.array(self.stats['cbf_ms']) if self.stats['cbf_ms'] else np.array([0.0])
        snap = self.state.snapshot() if self.state else {}
        dur = max(1e-6, self.now() - self.t_run0)
        spreads = [s['arrival_spread'] for s in self.steps_out if s['arrival_spread'] is not None]
        plans = [s['plan_ms'] for s in self.steps_out]
        holds = [s['hold_rms_m'] for s in self.steps_out if s['hold_rms_m'] is not None]
        out = {
            'outcome': outcome, 'real': self.b.is_real, 'use_cbf': self.use_cbf, 'drones': self.names,
            'duration_s': dur, 'steps': self.steps_out,
            'transitions_completed': sum(1 for s in self.steps_out if s['all_arrived']),
            'min_ellipsoid_metric_measured': self.stats['min_metric'],
            'min_metric_pair': self.stats['min_metric_pair'],
            'separation_breaches': sum(1 for e in self.stats['events']
                                       if e.get('event') == 'safety' and e.get('kind') == 'separation'),
            'plan_ms_max': max(plans) if plans else None,
            'arrival_spread_max_s': max(spreads) if spreads else None,
            'hold_rms_max_m': max(holds) if holds else None,
            'telemetry_age_ms': {'mean': float(np.nanmean(ages)), 'p95': float(np.nanpercentile(ages, 95)),
                                 'max': float(np.nanmax(ages))},
            'telemetry_rate_hz': {n: s.packets / dur for n, s in snap.items()},
            'cbf': {'cycles': self.stats['cycles'], 'active_cycles': self.stats['cbf_active'],
                    'fallbacks': self.stats['cbf_fallback'], 'solve_ms_mean': float(np.nanmean(cbf_ms)),
                    'solve_ms_max': float(np.nanmax(cbf_ms))},
            'safety_events': self.stats['events'],
            'config': {k: getattr(arena, k) for k in ('R_XY', 'R_Z', 'CBF_MARGIN', 'CBF_GAMMA', 'V_MAX',
                                                       'A_MAX', 'LINK_TIMEOUT', 'FORMATION_TOL',
                                                       'TAKEOFF_HEIGHT')},
            'files': {'csv': self.log.csv_path, 'events': self.log.events_path},
        }
        if hasattr(self.b, 'min_true_metric'):
            out['min_ellipsoid_metric_true'] = self.b.min_true_metric
        if getattr(self.b, 'lh_time', None):
            out['lighthouse_fix_time_s'] = {n: {k: round(v, 1) for k, v in t.items()} for n, t in self.b.lh_time.items()}
        if self.ground:
            out['ground_test'] = True
            out['commands_swallowed'] = self.b.swallowed
        return out
