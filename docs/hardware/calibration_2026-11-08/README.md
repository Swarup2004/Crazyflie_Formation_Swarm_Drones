# Lighthouse calibration of 8 November 2026

This calibration is void since 9 November 2026, when the stations were re-fixed and the
floor axes changed. It is kept as the record for the 8 November flight report.

cf1 was calibrated once, during the lab session for the other project on this
hardware. This folder keeps the raw measurements so the result can be checked
for the report. No learning code or data came with it, only the Lighthouse
measurements.

## Method

9 floor marks at 0.5 m spacing, cf1 flat on each mark, both base stations seen
at every mark. A least squares fit solved each station (`lh_calibrate`). Worst
fit at any mark: 4.7 mm for station 1 and 5.9 mm for station 2 (target under
20 mm).

## Result

| Channel | Wall | x (m) | y (m) | z (m) | Tilt down |
|---|---|---|---|---|---|
| 1 | E | 2.993 | 0.093 | 4.090 | 38.0 deg |
| 2 | N | 0.018 | 2.998 | 4.031 | 38.2 deg |

The drone file is `config/lighthouse_system.yaml`, the same solution in the same
frame as these samples. Crazyformation and the other project share this frame.

The floor tape has y reversed: tape (x, y) is world (x, -y).

`verify_result_marlas_frame.csv` has only the origin check (error under 1 cm).
Run `python -m scripts.lh_calibrate verify` for the full 9 mark check.

## Check flight, 8 November

`scripts/fly_marks` flew 4 marks at +/-0.5 m with this calibration in a 180 degree
turned frame. cf1's estimate was within 1 cm of every target, and it went first to
the corner predicted, far from both stations.

A second run in the shared frame (`logs/2026-11-08_201759_E7E7E7E701.csv`) hit the
4 marks in the expected order, checked by eye against the tape. cf1's estimate was
within 0.7 cm of every target while holding over a mark. No aborts.
