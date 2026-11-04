"""Run logs: every run writes timestamped files to logs/ (CLAUDE.md rule).

  <stamp>_<tag>.csv           one row per drone per control cycle
  <stamp>_<tag>_events.jsonl  plans, arrivals, safety events (written as they happen)
  <stamp>_<tag>_summary.json  all metrics of the run (written at the end)
"""
import csv
import json
import os

import numpy as np

from scripts import cf_common as dc

COLUMNS = ['t', 'phase', 'step', 'drone', 'x', 'y', 'z', 'vx', 'vy', 'vz',
           'ref_x', 'ref_y', 'ref_z', 'nom_x', 'nom_y', 'nom_z', 'goal_x', 'goal_y', 'goal_z',
           'u_x', 'u_y', 'u_z', 'vbat', 'n_bs', 'age_ms', 'link_quality', 'cbf_active', 'cbf_ms',
           'min_metric', 'true_x', 'true_y', 'true_z']


def _jsonable(o):
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, float) and (o != o or o in (float('inf'), float('-inf'))):
        return None
    raise TypeError(type(o))


class RunLogger:
    def __init__(self, tag):
        self.csv_path = dc.log_path(tag)
        base = self.csv_path[:-4]
        self.events_path = base + '_events.jsonl'
        self.summary_path = base + '_summary.json'
        self._csv = open(self.csv_path, 'w', newline='')
        self._w = csv.writer(self._csv)
        self._w.writerow(COLUMNS)
        self._ev = open(self.events_path, 'w')
        self._rows = 0

    def row(self, **v):
        self._w.writerow([_fmt(v.get(c)) for c in COLUMNS])
        self._rows += 1
        if self._rows % 200 == 0:
            self._csv.flush()

    def event(self, t, event_type, **data):
        self._ev.write(json.dumps({'t': round(t, 3), 'event': event_type, **data}, default=_jsonable) + '\n')
        self._ev.flush()

    def summary(self, data):
        with open(self.summary_path, 'w') as f:
            json.dump(data, f, indent=1, default=_jsonable)

    def close(self):
        for f in (self._csv, self._ev):
            try:
                f.close()
            except Exception:
                pass


def _fmt(v):
    if v is None:
        return ''
    if isinstance(v, (float, np.floating)):
        return '' if v != v else f'{v:.4f}'
    if isinstance(v, (bool, np.bool_)):
        return int(v)
    return v
