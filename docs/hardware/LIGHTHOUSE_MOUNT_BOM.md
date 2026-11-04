# Lighthouse base station mounts: options and bill of materials (India)

Draft, 5 November 2026. Prices are indicative listings found online and must be
confirmed with the seller before buying. GST and delivery may be extra.

## What matters for a Lighthouse mount

1. **It must not move.** Every drone computes its position from where the base
   stations are. If a base station sags, wobbles or drifts, the whole world frame
   moves, and the geometry has to be redone. Stiffness matters more than length.
2. **High and tilted down.** Each base station about 2 to 3 m up, near a corner
   of the flight area, tilted about 25 to 35 degrees down towards the centre.
3. **Standard camera thread.** The SteamVR Base Station 2.0 mounts on a 1/4 inch
   camera thread, so a camera ball head gives the tilt.
4. **Power.** Each base station needs mains power; plan the cable route.

## Will 2020 aluminium extrusion work?

Yes as a material, with two cautions.

- **Lengths.** Hobby shops (Robu, Probots) sell 2020 only up to about 1 to 1.5 m.
  Industrial aluminium profile dealers (search IndiaMART for "20x20 aluminium
  profile") sell it in 10 ft (about 3 m) or 6 m lengths and usually cut to size.
  4.5 m in one piece is possible from those dealers, not from Robu.
- **Long free spans sag.** Rough estimate for a 4.5 m bar supported only at its
  two ends, with two base stations on it (values are estimates, not tests):

| Section | Sag in the middle |
|---|---|
| 2020 aluminium extrusion | about 7 cm, and it will wobble |
| 20x20x1.6 mild steel square tube | about 4 cm |
| 25x25x2 mild steel square tube | about 2.5 cm |
| 40x20x1.6 mild steel tube, 40 side vertical | about 1 cm |

So: either support the bar every 1 to 1.5 m from the cage, or put each base
station close to a cage post on a short arm, or use 40x20 tube for a long span.

## Joining several 1 m pieces of 2020 into one long bar

Possible but not recommended for a long free span: each joint adds play. If you
do it, join each pair of pieces with **two straight joining plates** (one on each
of two opposite faces) using M5 T-nuts and M5 x 10 bolts, and fix the bar to the
cage at every joint so no joint hangs in free air.

## Connecting to the cage

- **Cage made of extrusion:** 90 degree corner brackets (L brackets) with M5
  T-nuts and bolts. One or two brackets at each place a bar meets a post.
- **Cage made of round or square tube:** U-bolt clamps or pipe clamps sized for
  the cage tube, with a rubber strip between steel and aluminium.
- **Base station to the bar:** a camera ball head with a 1/4 inch screw, fixed
  to the bar either with a clamp that grips 20 to 40 mm tube, or (on 2020
  extrusion) an M5 T-nut plus a small plate drilled for the 1/4 inch screw.

## Bill of materials, option A: 2020 aluminium (layout to be confirmed)

| Item | Qty | Indicative price | Note |
|---|---|---|---|
| 20x20 V-slot or T-slot aluminium profile, 4.5 m (cut from 6 m) | 2 | about ₹210 to ₹280 per m from profile dealers | Robu: ₹489 per 1 m piece, ₹599 per 1.5 m |
| 90 degree corner bracket for 2020 (elbow), with M5 hardware | 4 to 8 | check | 2 per bar end; more if supported at joints |
| Straight joining plate for 2020 (only if joining short pieces) | 2 per joint | check | two plates per joint |
| M5 sliding T-nuts for 2020, pack of 10 | 3 packs | check (Robu EasyMech) | brackets, plates, base station plates |
| M5 x 10 mm bolts | 30 | check | |
| Camera ball head with 1/4 inch screw | 4 | check | one per base station |
| Tube clamp with 1/4 inch stud, or drilled plate on T-nut | 4 | check | holds each ball head |
| Extension board and cable ties | as needed | check | mains power to 4 base stations |

## Bill of materials, option B: mild steel square tube

| Item | Qty | Indicative price | Note |
|---|---|---|---|
| MS square tube 20x20x1.6 (or 25x25x2, or 40x20x1.6 for long spans), standard 6 m length cut to 4.5 m | 2 | about ₹50 to ₹60 per kg plus GST; 20x20x1.6 weighs about 0.88 kg per m, so about ₹300 per 6 m length | local steel dealers cut to length |
| Elbows: weld at the fabricator, or bolt with steel L angle pieces | 4 | fabricator quote | plastic square-pipe elbows are too weak |
| Clamps to the cage (U-bolts or pipe clamps) with rubber strip | 4 to 8 | check | depends on the cage tube size |
| Camera ball head and tube clamp with 1/4 inch stud | 4 each | check | as in option A |

## Sources for the prices

- Robu 2020 profile, 1500 mm: https://st.robu.in/product/easymech-20x20-t-slot-aluminium-extrusion-profile-1500-mm
- Robu M5 T-nuts for 2020: https://st.robu.in/?p=886062
- 2020 profile per metre, IndiaMART city listings: https://m.indiamart.com/city/chennai/aluminium-profiles.html and https://m.indiamart.com/city/jodhpur/aluminium-profiles.html?biz=10
- MS square pipe listings: https://m.indiamart.com/impcat/ms-square-pipe.html
