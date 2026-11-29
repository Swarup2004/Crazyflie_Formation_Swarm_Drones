# Quiet LED firmware

Crazyflie firmware release 2025.02 (commit 16c5630707e9, the version on our drones)
with a small LED change. The official firmware cannot save the LED setting, so a
permanent change needs a custom build.

## What changes

Only charging status and errors can light an LED. Everything else stays dark.

| Light | Stock | This build |
|---|---|---|
| Boot light show and steady blue LEDs | On | Off |
| Blinking red while running | On | Off |
| Flicker on radio traffic | On | Off |
| While charging | Blue | Red blink, 1 per second, front left |
| Fully charged | Steady blue | Blue blink, 1 per second, back left |
| Short flash at power on | On | Off |
| Low battery red | On | On |
| Self test failure red | On | On |
| Crash pattern, both reds | On | On |
| Ground station control (`led.bitmask`) | Works | Works |

The change only touches LEDs, in three source files (`led_quiet.patch`).

A dark drone looks the same whether it is on or off. The charging lights only show while
the drone is switched on. The blue LED at the back right belongs to the radio chip, which
turns it on at power on, so it can light briefly until the main processor switches it off.

## Files

- `cf2_led_quiet_2025.02.bin`: the quiet firmware.
- `cf2_stock_2025.02.bin`: the same version without the change, built here for rollback.
- `led_quiet.patch`: the exact source change.

Built with Arm GNU Toolchain 13.2.rel1. It reports `firmware.modified` = 1 on the drone,
which is the correct label for a changed build.

## Status

Current build flashed to cf1, cf2 and cf3 on 9 November 2026, main processor only. After
the flash, each drone connected on its usual address, reported `firmware.modified` = 1, and
its stored Lighthouse geometry and calibration were identical to a copy read before
flashing. None of the drones has flown on this firmware. Fly each drone alone once before
using it in a formation. cf2 stays grounded until it is inspected after its fall on
8 November. All of this also applies to the other project that shares these drones.

To go back to stock, flash `cf2_stock_2025.02.bin` the same way.
