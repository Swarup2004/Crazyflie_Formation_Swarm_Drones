"""Simulation videos (MP4) of the shape formations, drawn with the 3D console's scene.

    python -m scripts.make_videos              # all videos
    python -m scripts.make_videos --only show4 # one of: show3, show4, cross, faults

Videos (docs/videos/):
    sim_show_4drones.mp4     final design: 4 drones, 4 base stations, line, square, diamond,
                             tetrahedron (3D), rotating square, line. CBF on.
    sim_show_3drones_lab.mp4 the lab today: 3 drones in the 2 x 2 m box, line, triangle,
                             vertical triangle (3D), rotating triangle, line. Same sequence as
                             the real flight of 9 Nov 2026 (Log 2). CBF on.
    sim_cross_cbf_off_vs_on.mp4  crossing stress test, CBF off (left) and on (right).

Each run is a normal simulator run (python -m scripts.run_show --sim ...), so it also writes its
logs to logs/. Needs ffmpeg: either on the PATH or from `pip install imageio-ffmpeg`.
"""
import argparse
import os
import re
import subprocess
import sys

from scripts import cf_common as dc

OUT = os.path.join(dc.ROOT, 'docs', 'videos')
FPS = 20            # frames are logged every 50 ms, so 20 fps is real time
DPI = 110           # 14 x 8 in -> 1540 x 880 px

# key: [(video name, run_show arguments, title)]. The lab video comes first: the others switch
# this process to the final 4-station layout, which cannot be undone.
RUNS = {
    'show3': [('sim_show_3drones_lab', ['--sim', '--today', '--only', 'cf1', 'cf2', 'cf3', '--sequence', 'show',
                                        '--hold', '5'],
               'Simulation: 3 drones in the lab flight box (as flown on 9 Nov), CBF on')],
    'show4': [('sim_show_4drones', ['--sim', '--sequence', 'show', '--hold', '5'],
               'Simulation: final design, 4 drones and 4 base stations, CBF on')],
    'cross': [('sim_cross_cbf_off', ['--sim', '--sequence', 'cross', '--no-cbf'],
               'Crossing test, CBF OFF (baseline)'),
              ('sim_cross_cbf_on', ['--sim', '--sequence', 'cross'], 'Crossing test, CBF ON')],
    # Emergencies: a fault injected 25 s into the 4-drone show; the safety monitor must land all.
    'faults': [('sim_emergency_link_loss', ['--sim', '--sequence', 'show', '--hold', '5', '--inject', 'link:cf2@25'],
                'Emergency: cf2 loses its radio link, safety monitor lands all'),
               ('sim_emergency_flyaway', ['--sim', '--sequence', 'show', '--hold', '5', '--inject', 'flyaway:cf3@25'],
                'Emergency: cf3 flies away, safety monitor lands all'),
               ('sim_emergency_low_battery', ['--sim', '--sequence', 'show', '--hold', '5', '--inject', 'battery:cf1@25'],
                'Emergency: cf1 battery low, safety monitor lands all'),
               ('sim_emergency_lighthouse_loss', ['--sim', '--sequence', 'show', '--hold', '5', '--inject',
                                                  'lighthouse:cf4@25'],
                'Emergency: cf4 loses Lighthouse tracking, safety monitor lands all')],
}


def ffmpeg():
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        return 'ffmpeg'


def simulate(args):
    """Run one simulator show and return its summary file."""
    p = subprocess.run([sys.executable, '-W', 'ignore', '-m', 'scripts.run_show'] + args, cwd=dc.ROOT,
                       capture_output=True, text=True)
    m = re.search(r'Logs: (\S+)\.csv', p.stdout)
    if not m:
        sys.exit(f'simulation failed: {args}\n{p.stdout[-800:]}\n{p.stderr[-800:]}')
    out = re.search(r'outcome\s*:\s*(.*)', p.stdout)
    print(f"  {' '.join(args)} -> {out.group(1) if out else '?'}")
    return m.group(1) + '_summary.json'


def render(summary, path, title=None, final=True):
    if final:
        from config import site
        site.use_final_layout()
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter, FuncAnimation
    from scripts import analyze_run, view3d
    plt.rcParams['animation.ffmpeg_path'] = ffmpeg()
    analyze_run.style(plt)
    plt.rcParams['axes.grid'] = False
    names, frames, t = view3d.load_replay(summary)
    fig = plt.figure(figsize=(14, 8))
    scene = view3d.Scene(fig, names, title or t, controls=False)
    ks = list(range(len(frames))) + [len(frames) - 1] * FPS        # hold the last frame for 1 s
    anim = FuncAnimation(fig, lambda i: scene.draw(frames, ks[i], playback=True), frames=len(ks), cache_frame_data=False)
    anim.save(path, writer=FFMpegWriter(fps=FPS, bitrate=4000, extra_args=['-pix_fmt', 'yuv420p']), dpi=DPI)
    plt.close(fig)
    print(f'  wrote {os.path.relpath(path, dc.ROOT)} ({len(ks)} frames, {len(ks) / FPS:.0f} s)')


def side_by_side(left, right, path):
    subprocess.run([ffmpeg(), '-y', '-loglevel', 'error', '-i', left, '-i', right, '-filter_complex',
                    '[0:v][1:v]hstack=inputs=2[v]', '-map', '[v]', '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                    path], check=True)
    print(f'  wrote {os.path.relpath(path, dc.ROOT)}')


def concat(paths, path):
    """Join clips of the same size one after another."""
    lst = path + '.txt'
    with open(lst, 'w') as f:
        f.writelines(f"file '{p}'\n" for p in paths)
    subprocess.run([ffmpeg(), '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', lst,
                    '-c', 'copy', path], check=True)
    os.remove(lst)
    print(f'  wrote {os.path.relpath(path, dc.ROOT)}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--only', choices=list(RUNS), nargs='*', default=list(RUNS))
    args = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    for key in [k for k in RUNS if k in args.only]:
        print(key)
        done = []
        for name, run_args, title in RUNS[key]:
            path = os.path.join(OUT, name + '.mp4')
            render(simulate(run_args), path, title, final='--today' not in run_args)
            done.append(path)
        if key == 'cross':
            side_by_side(done[0], done[1], os.path.join(OUT, 'sim_cross_cbf_off_vs_on.mp4'))
        if key == 'faults':
            concat(done, os.path.join(OUT, 'sim_emergencies_all.mp4'))


if __name__ == '__main__':
    main()
