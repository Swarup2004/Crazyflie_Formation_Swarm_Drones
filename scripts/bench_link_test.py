"""Bench test (test ladder step 2): connect to all drones on ONE Crazyradio and
measure the link for 30 s. NO flying: no arming, no setpoints, motors stay off.

    python -m scripts.bench_link_test                  # all drones in config/drones.py, 30 s
    python -m scripts.bench_link_test --only cf1 cf2   # just these (repeat with 1, 2, 3, 4 drones)
    python -m scripts.bench_link_test --seconds 60 --period-ms 50
    python -m scripts.bench_link_test --sweep          # 1, 2, 3, 4 drones in turn (R2 table)

Every drone streams its battery voltage (pm.vbat) at --period-ms (default 50 ms,
so 20 Hz, the FR3 / R2 target). Once per second it prints, per drone:
battery, link quality, uplink RSSI, ping latency (95th percentile), received
log rate and packet loss.

Loss is counted from the firmware timestamps: a gap longer than 1.5 periods
means packets were missed.

Writes two files to logs/:
  <date>_<time>_bench_link.csv          one row per received log packet
  <date>_<time>_bench_link_summary.csv  one row per drone (for the report)

Ctrl+C stops early and still saves both files.
"""
import argparse
import csv
import statistics
import sys
import threading
import time

import cflib.crtp
from cflib.crazyflie.log import LogConfig
from cflib.drivers.crazyradio import get_serials

from config import drones
from scripts import cf_common as dc
from scripts.swarm_check import close_all, connect_all


class LinkMonitor:
    """Collects log packets and link statistics for one drone."""

    def __init__(self, name, scf, period_ms, t0, lock, rows):
        self.name, self.scf, self.cf = name, scf, scf.cf
        self.period_ms = period_ms
        self.t0, self.lock, self.rows = t0, lock, rows
        self.vbat = None
        self.link_quality = None   # % of packets acked by the drone, from the Crazyradio
        self.uplink_rssi = None    # dBm, signal strength seen by the drone
        self.latency_ms = None     # 95th percentile ping round trip
        self.first_ts = None
        self.last_ts = None
        self.received = 0
        self.missed = 0
        self.window = 0            # packets since the last printout
        self.lq_samples = []
        self.latency_samples = []
        self.vbat_samples = []

        stats = self.cf.link_statistics
        stats.link_quality_updated.add_callback(self._on_lq)
        stats.uplink_rssi_updated.add_callback(self._on_rssi)
        stats.latency_updated.add_callback(self._on_latency)

        self.conf = LogConfig(name='bench', period_in_ms=period_ms)
        self.conf.add_variable('pm.vbat', 'float')
        self.conf.data_received_cb.add_callback(self._on_data)

    def start(self):
        self.cf.log.add_config(self.conf)
        self.conf.start()

    def stop(self):
        try:
            self.conf.stop()
        except Exception:
            pass

    def _on_lq(self, value):
        self.link_quality = value
        self.lq_samples.append(value)

    def _on_rssi(self, value):
        self.uplink_rssi = value

    def _on_latency(self, value):
        self.latency_ms = value
        self.latency_samples.append(value)

    def _on_data(self, ts, data, _):
        with self.lock:
            if self.last_ts is not None:
                gap = ts - self.last_ts
                if gap > 1.5 * self.period_ms:
                    self.missed += round(gap / self.period_ms) - 1
            else:
                self.first_ts = ts
            self.last_ts = ts
            self.received += 1
            self.window += 1
            self.vbat = data['pm.vbat']
            self.vbat_samples.append(self.vbat)
            self.rows.append((round(time.time() - self.t0, 3), self.name, ts, round(self.vbat, 3),
                              self.link_quality, self.uplink_rssi, self.latency_ms))

    def loss_pct(self):
        total = self.received + self.missed
        return 100.0 * self.missed / total if total else None

    def rate_hz(self):
        if self.received < 2:
            return None
        return (self.received - 1) * 1000.0 / (self.last_ts - self.first_ts)

    def summary(self, seconds):
        def mean(v):
            return round(statistics.fmean(v), 2) if v else None
        return {
            'drone': self.name,
            'uri': drones.URIS[self.name],
            'drones_on_radio': None,  # filled in by main
            'seconds': round(seconds, 1),
            'period_ms': self.period_ms,
            'packets_received': self.received,
            'packets_missed': self.missed,
            'loss_pct': None if self.loss_pct() is None else round(self.loss_pct(), 2),
            'rate_hz': None if self.rate_hz() is None else round(self.rate_hz(), 2),
            'vbat_start': round(self.vbat_samples[0], 3) if self.vbat_samples else None,
            'vbat_min': round(min(self.vbat_samples), 3) if self.vbat_samples else None,
            'link_quality_mean': mean(self.lq_samples),
            'link_quality_min': round(min(self.lq_samples), 1) if self.lq_samples else None,
            'latency_p95_ms_mean': mean(self.latency_samples),
            'latency_p95_ms_max': round(max(self.latency_samples), 1) if self.latency_samples else None,
        }


def fmt(v, spec, unit=''):
    return '   --' if v is None else f'{v:{spec}}{unit}'


def measure(names, seconds, period_ms, tag='bench_link'):
    """Connect to `names`, measure for `seconds`, save logs. Returns the per-drone summaries."""
    print(f'Connecting to {names} over one Crazyradio (channel {drones.CHANNEL}, {drones.DATARATE})...')
    links, errors = connect_all({n: drones.URIS[n] for n in names})
    for n in names:
        if n not in links:
            print(f'  {n}: not found ({errors.get(n, "timeout")[:60]})')
    if not links:
        print('No drone connected. Is the Crazyradio plugged in, are the drones on, and do they have'
              ' their addresses (python -m scripts.set_address <n>)?')
        return []
    print(f'{len(links)} of {len(names)} connected. Measuring for {seconds:.0f} s, no flying.'
          ' Ctrl+C stops early.\n')

    lock = threading.Lock()
    rows = []
    t0 = time.time()
    monitors = [LinkMonitor(n, links[n], period_ms, t0, lock, rows) for n in names if n in links]
    csv_path = dc.log_path(tag)
    summary_path = csv_path[:-4] + '_summary.csv'

    try:
        for m in monitors:
            m.start()
        print(f"{'t [s]':>6}  {'drone':<5} {'battery':>8} {'link q.':>8} {'RSSI':>8} "
              f"{'ping p95':>9} {'rate':>8} {'loss':>7}")
        next_print = t0 + 1.0
        while time.time() - t0 < seconds:
            time.sleep(max(0.0, next_print - time.time()))
            next_print += 1.0
            with lock:
                for m in monitors:
                    print(f'{time.time() - t0:6.1f}  {m.name:<5} {fmt(m.vbat, "6.2f", " V")} '
                          f'{fmt(m.link_quality, "6.1f", " %")} {fmt(m.uplink_rssi, "4.0f", " dBm")} '
                          f'{fmt(m.latency_ms, "6.1f", " ms")} {m.window * 1.0:5.1f} Hz '
                          f'{fmt(m.loss_pct(), "5.1f", " %")}', flush=True)
                    m.window = 0
            if len(monitors) > 1:
                print()
    except KeyboardInterrupt:
        print('\nStopped early (Ctrl+C).')
    finally:
        seconds = time.time() - t0
        for m in monitors:
            m.stop()
        close_all(links)

        with lock:
            with open(csv_path, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t_s', 'drone', 'fw_ts_ms', 'vbat_v', 'link_quality_pct', 'uplink_rssi_dbm',
                            'latency_p95_ms'])
                w.writerows(rows)
            summaries = [m.summary(seconds) for m in monitors]
        for s in summaries:
            s['drones_on_radio'] = len(monitors)
        with open(summary_path, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(summaries[0]))
            w.writeheader()
            w.writerows(summaries)

        print(f'\nSummary ({len(monitors)} drone(s) on one radio, {seconds:.1f} s, '
              f'target {1000 / period_ms:.0f} Hz each):')
        for s in summaries:
            print(f"  {s['drone']:<5} rate {fmt(s['rate_hz'], '5.1f', ' Hz')}  loss {fmt(s['loss_pct'], '5.2f', ' %')}"
                  f"  link q. mean {fmt(s['link_quality_mean'], '5.1f', ' %')}"
                  f"  ping p95 max {fmt(s['latency_p95_ms_max'], '5.1f', ' ms')}"
                  f"  battery {fmt(s['vbat_start'], '.2f')} -> min {fmt(s['vbat_min'], '.2f', ' V')}")
        print(f'\nSaved: {csv_path}\n       {summary_path}')
    return summaries


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--only', nargs='*', default=None, help='names from config/drones.py')
    ap.add_argument('--seconds', type=float, default=30.0, help='test length [s]')
    ap.add_argument('--period-ms', type=int, default=50, help='log period per drone [ms] (50 = 20 Hz)')
    ap.add_argument('--sweep', action='store_true',
                    help='run with the first 1, 2, 3 ... drones in turn (R2: 1, 2, 3 and 4 drones)')
    args = ap.parse_args()

    names = args.only or list(drones.URIS)
    unknown = [n for n in names if n not in drones.URIS]
    if unknown:
        sys.exit(f'Unknown drone(s) {unknown}. Names in config/drones.py: {list(drones.URIS)}')
    if not get_serials():
        sys.exit('No Crazyradio found. Plug it in and run again.')
    cflib.crtp.init_drivers()

    if not args.sweep:
        if not measure(names, args.seconds, args.period_ms):
            sys.exit(1)
        return

    rows = []
    for k in range(1, len(names) + 1):
        print(f'\n===== Sweep: {k} drone(s) on the radio =====')
        rows += measure(names[:k], args.seconds, args.period_ms, tag=f'bench_link_{k}drones')
        time.sleep(2.0)
    if not rows:
        sys.exit(1)
    path = dc.log_path('bench_sweep')
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"\n{'drones':>6} {'mean rate':>10} {'worst loss':>11} {'worst ping p95':>15}")
    for k in sorted({r['drones_on_radio'] for r in rows}):
        rs = [r for r in rows if r['drones_on_radio'] == k]
        rate = statistics.fmean([r['rate_hz'] for r in rs if r['rate_hz'] is not None] or [0])
        loss = max([r['loss_pct'] for r in rs if r['loss_pct'] is not None] or [0])
        ping = max([r['latency_p95_ms_max'] for r in rs if r['latency_p95_ms_max'] is not None] or [0])
        print(f'{k:6d} {rate:8.1f} Hz {loss:9.2f} % {ping:12.1f} ms')
    print(f'\nSweep table: {path}')


if __name__ == '__main__':
    main()
