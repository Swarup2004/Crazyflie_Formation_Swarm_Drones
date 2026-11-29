"""Figures for the final report, from the 29 Nov 2026 four-drone flight log."""
import csv, json, os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scripts import analyze_run

HERE = os.path.dirname(os.path.abspath(__file__))
RUN = 'logs/2026-11-29_225207_show_real_cbf'
analyze_run.style(plt)
COL = {'cf1': '#2a78d6', 'cf2': '#e8643c', 'cf3': '#1ea37a', 'cf4': '#e6a817'}
rows = list(csv.DictReader(open(RUN + '.csv')))
summ = json.load(open(RUN + '_summary.json'))
by = {n: [r for r in rows if r['drone'] == n] for n in COL}
t0 = min(float(r['t']) for r in rows if r['phase'] != 'takeoff' or float(r['z']) > 0.05)

# Figure 1: top and side view of the real flight
fig, ax = plt.subplots(1, 2, figsize=(10, 4.2))
for n, r in by.items():
    fl = [x for x in r if x['phase'] in ('takeoff', 'move', 'hold', 'land')]
    xs = [float(x['x']) for x in fl]; ys = [float(x['y']) for x in fl]; zs = [float(x['z']) for x in fl]
    ax[0].plot(xs, ys, color=COL[n], lw=1.4, label=n)
    ax[1].plot(xs, zs, color=COL[n], lw=1.4, label=n)
ax[0].set_title('Top view (real flight, 29 Nov)'); ax[0].set_xlabel('x [m]'); ax[0].set_ylabel('y [m]')
ax[0].set_aspect('equal'); ax[0].set_xlim(-1.8, 1.8); ax[0].set_ylim(-1.5, 1.5)
ax[1].set_title('Side view'); ax[1].set_xlabel('x [m]'); ax[1].set_ylabel('z [m]')
ax[1].set_xlim(-1.8, 1.8); ax[1].set_ylim(0, 2.0)
ax[0].legend(loc='lower right', ncol=2, fontsize=9)
fig.tight_layout(); fig.savefig(os.path.join(HERE, 'fig_flight_paths.png'), dpi=170); plt.close(fig)

# Figure 2: closest pair and battery over time, with shape names
fig, ax = plt.subplots(2, 1, figsize=(10, 4.6), sharex=True)
t = sorted({float(r['t']) for r in rows})
mm = {}
for r in rows:
    if r['min_metric']:
        mm[float(r['t'])] = min(mm.get(float(r['t']), 99), float(r['min_metric']))
tt = sorted(mm)
ax[0].plot(tt, [min(mm[k], 7) for k in tt], color='#2a78d6')
ax[0].axhline(1, ls=':', color='#444'); ax[0].text(tt[0], 1.15, 'keep-out boundary (1)', fontsize=8, color='#444')
ax[0].set_ylabel('closest pair'); ax[0].set_ylim(0, 7)
for n, r in by.items():
    ax[1].plot([float(x['t']) for x in r if x['vbat']], [float(x['vbat']) for x in r if x['vbat']], color=COL[n], lw=1.2, label=n)
ax[1].axhline(3.2, ls=':', color='#c8551b'); ax[1].text(tt[0], 3.22, 'normal land-all limit 3.2 V', fontsize=8, color='#c8551b')
ax[1].set_ylabel('battery [V]'); ax[1].set_xlabel('time in run [s]'); ax[1].legend(ncol=4, fontsize=8, loc='upper right')
ev = [json.loads(l) for l in open(RUN + '_events.jsonl')]
for e in ev:
    if e['event'] == 'plan':
        for a in ax: a.axvline(e['t'], color='#bbb', lw=0.8)
        ax[0].text(e['t'] + 0.3, 6.3, e['step'].replace('_', ' '), fontsize=8, color='#555')
lo = min(float(r['t']) for r in rows if r['phase'] == 'takeoff')
ax[1].set_xlim(lo - 1, max(t) + 1)
fig.tight_layout(); fig.savefig(os.path.join(HERE, 'fig_flight_timeline.png'), dpi=170); plt.close(fig)
print('ok')
