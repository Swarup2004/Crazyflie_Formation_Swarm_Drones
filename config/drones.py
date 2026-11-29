"""The Crazyflies in the lab. Edit this list if you add or rename drones.

All of them share ONE Crazyradio: same channel (80) and data rate (2M),
but every drone needs its OWN address (last byte 01, 02, 03 ...).
Give each drone its address once with:  python -m scripts.set_address <number>
Put a label with the number on each drone.

Addresses E7E7E7E701 to E7E7E7E704 (see CLAUDE.md, Architecture).
"""

CHANNEL = 80
DATARATE = '2M'
DEFAULT_URI = f'radio://0/{CHANNEL}/{DATARATE}/E7E7E7E7E7'  # factory address


def address(number):
    return 0xE7E7E7E700 + number


def uri(number):
    return f'radio://0/{CHANNEL}/{DATARATE}/{address(number):010X}'


# number -> name. cf1, cf2 and cf3 got these addresses on 8 Nov 2026 (no need to run
# set_address again) and all three have a Lighthouse deck. cf4 is not set up yet.
DRONES = {
    1: 'cf1',
    2: 'cf2',
    3: 'cf3',
    4: 'cf4',
}

URIS = {name: uri(n) for n, name in DRONES.items()}
