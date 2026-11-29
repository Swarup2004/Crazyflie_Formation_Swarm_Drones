"""Which layout a run uses.

config/lighthouse.py (INSTALLED) and config/arena.py (FLIGHT_BOX) describe the
lab TODAY: what is on the walls and where it is safe to fly. Real and ground
runs always use that.

The simulator, the tests and the reference numbers describe the FINAL design
(4 base stations, full geofence), unless asked to rehearse today's setup with
--today. use_final_layout() switches the two settings for this process only.
"""
from config import arena, lighthouse

FINAL_INSTALLED = {bs['wall']: bs['channel'] for bs in lighthouse.BASE_STATIONS}


def use_final_layout():
    lighthouse.INSTALLED = dict(FINAL_INSTALLED)
    lighthouse.USE_MEASURED = False
    arena.FLIGHT_BOX = None


def describe():
    walls = ', '.join(f'{w} (ch {c})' for w, c in lighthouse.INSTALLED.items())
    box = 'full geofence' if arena.FLIGHT_BOX is None else f'flight box {arena.FLIGHT_BOX}'
    return f'{len(lighthouse.INSTALLED)} base stations: {walls}; {box}'
