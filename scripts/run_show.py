"""Fly a formation sequence with the full ground station: simulator or real drones.

Simulator (test ladder step 1, safe to run any time):
    python -m scripts.run_show --sim                         # 4 drones, full shape show, CBF on
    python -m scripts.run_show --sim --no-cbf                # baseline (no safety filter)
    python -m scripts.run_show --sim --sequence cross        # CBF stress test through the centre
    python -m scripts.run_show --sim --inject link:cf2@25    # failure injection
    python -m scripts.run_show --sim --realtime              # watch it at real speed
    python -m scripts.run_show --sim --view                  # watch it live in 3D

Rehearse today's lab (only the installed base stations, flight box):
    python -m scripts.run_show --sim --today --only cf1 --sequence hover

Ground test (week 2, real drones on the floor, NOTHING flies, no "yes" needed):
    python -m scripts.run_show --ground --sequence show                 # telemetry age and rate over a run
    python -m scripts.run_show --ground --inject link:cf2@20            # failsafe detection on the real radio
    (carry a drone out of the geofence or next to another one: the monitor must fire)

Real drones (ASKS FOR "yes" BEFORE TAKEOFF):
    python -m scripts.run_show --real --only cf1 --sequence hover      # step 3
    python -m scripts.run_show --real --only cf1 cf2 --sequence show   # step 4
    python -m scripts.run_show --real --sequence sync                  # step 5
    python -m scripts.run_show --real --sequence show                  # step 6 / final
    python -m scripts.run_show --real --sequence show --inject flyaway:cf3@40

Sequences: show (line, square, diamond, tetrahedron, rotating square, line),
hover, sync (parallel moves, then front and back pairs alternately), cross.

During a real flight:  SPACE = land all,  K = cut all motors,
Ctrl+C = land all (again = cut motors).
Logs: logs/<stamp>_show_<sim|real>_<cbf|baseline>.csv, _events.jsonl, _summary.json
"""
import argparse
import sys

from config import arena, drones
from gcs import faults
from gcs.keyboard import KeyWatcher
from gcs.mission import SEQUENCES, Mission, build_sequence


def confirm(names):
    print(f'\nREADY TO FLY {names} at {arena.TAKEOFF_HEIGHT} m, then the formation sequence.')
    print('Check: arena clear, net closed, someone at the keyboard.  SPACE = land all, K = kill.')
    return input('Type yes to take off: ').strip().lower() == 'yes'


def print_summary(s):
    print('\n==== Summary ====')
    print(f"outcome                 : {s['outcome']}")
    print(f"CBF                     : {'on' if s['use_cbf'] else 'off (baseline)'}")
    print(f"transitions completed   : {s['transitions_completed']} of {len(s['steps'])}")
    m = s['min_ellipsoid_metric_measured']
    print(f"min ellipsoid distance  : {m:.2f} measured (must stay >= 1)" if m != float('inf') else
          'min ellipsoid distance  : --')
    if 'min_ellipsoid_metric_true' in s:
        print(f"                          {s['min_ellipsoid_metric_true']:.2f} true (simulator)")
    if s['plan_ms_max'] is not None:
        print(f"plan time max           : {s['plan_ms_max']:.1f} ms (FR5 target 100 ms)")
    if s['arrival_spread_max_s'] is not None:
        print(f"arrival spread max      : {s['arrival_spread_max_s']:.2f} s (FR5 target 0.5 s)")
    if s['hold_rms_max_m'] is not None:
        print(f"formation RMS max       : {100 * s['hold_rms_max_m']:.1f} cm (target 5 cm)")
    a = s['telemetry_age_ms']
    print(f"telemetry age           : mean {a['mean']:.0f} ms, p95 {a['p95']:.0f} ms, max {a['max']:.0f} ms"
          ' (FR3 target 50 ms)')
    print('telemetry rate          : ' + ', '.join(f'{n} {r:.1f} Hz' for n, r in s['telemetry_rate_hz'].items()))
    if s['use_cbf']:
        c = s['cbf']
        print(f"CBF                     : active in {c['active_cycles']} of {c['cycles']} cycles, "
              f"solve mean {c['solve_ms_mean']:.2f} ms, max {c['solve_ms_max']:.1f} ms, fallbacks {c['fallbacks']}")
    for e in s['safety_events']:
        print(f"safety event            : t={e['t']:.2f} s {e.get('kind', e['event'])}: {e.get('detail', '')}")
    print(f"\nLogs: {s['files']['csv']}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--sim', action='store_true', help='virtual drones')
    mode.add_argument('--real', action='store_true', help='real Crazyflies over the Crazyradio')
    mode.add_argument('--ground', action='store_true',
                      help='real Crazyflies, NOTHING flies: commands are swallowed (week 2 ground tests)')
    ap.add_argument('--only', nargs='*', default=None, help='drone names (default: all in config/drones.py)')
    ap.add_argument('--sequence', default='show', choices=SEQUENCES)
    ap.add_argument('--no-cbf', action='store_true', help='baseline: no CBF safety filter')
    ap.add_argument('--hold', type=float, default=None, help=f'hold per shape [s] (default {arena.HOLD_TIME})')
    ap.add_argument('--inject', nargs='*', default=[], help='faults KIND:DRONE@SECONDS (link, battery, flyaway, jump, lighthouse)')
    ap.add_argument('--realtime', action='store_true', help='simulator: run at real speed')
    ap.add_argument('--seed', type=int, default=1, help='simulator random seed')
    ap.add_argument('--view', action='store_true', help='simulator: watch it live in 3D (scripts/view3d.py)')
    ap.add_argument('--today', action='store_true',
                    help="simulator: rehearse today's lab setup (installed base stations, flight box) "
                         'instead of the final 4-station design')
    args = ap.parse_args()
    from config import site
    if args.sim and not args.today:
        site.use_final_layout()
    print(f'Layout: {site.describe()}')
    if args.view:
        if not args.sim:
            sys.exit('--view works with --sim. For a real flight, replay its log: python -m scripts.view3d --replay ...')
        from scripts import view3d
        sys.argv = (['view3d', '--sim', '--sequence', args.sequence, '--seed', str(args.seed)]
                    + (['--no-cbf'] if args.no_cbf else []) + (['--hold', str(args.hold)] if args.hold else [])
                    + (['--drones', str(len(args.only))] if args.only else [])
                    + (['--inject', *args.inject] if args.inject else [])
                    + (['--today'] if args.today else []))
        view3d.main()
        return

    names = args.only or list(drones.URIS)
    if args.real and args.no_cbf and args.sequence == 'cross':
        sys.exit('Refused: the cross sequence without the CBF ends in a collision (see the simulator).'
                 ' On real drones run the baseline only with --sequence show.')
    try:
        fault_list = [faults.parse(f) for f in args.inject]
    except ValueError as e:
        sys.exit(str(e))
    steps = build_sequence(args.sequence, len(names), args.hold)

    if args.sim:
        from sim.sim_swarm import SimSwarm
        backend = SimSwarm(names=names, realtime=args.realtime, seed=args.seed)
    else:
        from gcs.swarm_manager import CrazyflieSwarm, GroundOnly
        backend = CrazyflieSwarm()
        if args.ground:
            backend = GroundOnly(backend)

    where = 'sim' if args.sim else ('ground' if args.ground else 'real')
    tag = f"{args.sequence}_{where}_{'baseline' if args.no_cbf else 'cbf'}"
    title = {'sim': 'SIMULATOR', 'ground': 'GROUND TEST (real drones, nothing flies)', 'real': 'REAL DRONES'}[where]
    print(f"{title}: {names}, sequence {args.sequence}, "
          f"CBF {'off' if args.no_cbf else 'on'}" + (f', faults {args.inject}' if args.inject else ''))
    keys = KeyWatcher() if (args.real or args.ground or args.realtime) else None

    def ask(flying):
        # The key watcher reads the same keyboard, so it must not run during the prompt.
        if keys is not None:
            keys.pause()
        try:
            return confirm(flying)
        finally:
            if keys is not None:
                keys.resume()

    mission = Mission(backend, names, use_cbf=not args.no_cbf, tag=tag, keys=keys, confirm=ask,
                      faults=fault_list)
    if keys is not None:
        with keys:
            summary = mission.run(steps)
    else:
        summary = mission.run(steps)
    print_summary(summary)
    if summary.get('ground_test'):
        print(f"ground test: commands swallowed (never sent) {summary['commands_swallowed']}")
    print(f"      {summary['files']['csv'][:-4]}_summary.json")
    sys.exit(0 if summary['outcome'] == 'completed' else 1)


if __name__ == '__main__':
    main()
