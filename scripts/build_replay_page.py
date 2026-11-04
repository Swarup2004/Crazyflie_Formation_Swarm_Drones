"""Build the simulation replay page (docs/replay/index.html) from the template and
the latest simulation reference.

    python -m scripts.sim_reference        # first, if the simulation changed
    python -m scripts.build_replay_page
"""
import json
import os

from scripts import cf_common as dc
from scripts import vv_metrics as vm

FIG = os.path.join(dc.ROOT, 'docs', 'figures')
SRC = os.path.join(dc.ROOT, 'docs', 'replay', 'template.html')
OUT = os.path.join(dc.ROOT, 'docs', 'replay', 'index.html')


def main():
    replay = open(os.path.join(FIG, 'replay.json')).read()
    ref = json.load(open(os.path.join(FIG, 'sim_reference.json')))
    ref['metric_labels'] = {k: list(v) for k, v in vm.METRICS.items()}
    html = open(SRC).read()
    html = html.replace('__REPLAY__', replay.replace('</', '<\\/'))
    html = html.replace('__REFERENCE__', json.dumps(ref, separators=(',', ':')).replace('</', '<\\/'))
    with open(OUT, 'w') as f:
        f.write(html)
    print(f'Wrote {OUT} ({os.path.getsize(OUT) // 1024} KB)')


if __name__ == '__main__':
    main()
