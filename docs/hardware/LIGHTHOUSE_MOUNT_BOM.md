# Lighthouse base station mounts: options and bill of materials (India)

Draft, 5 November 2026. Prices are indicative listings found online and must be
confirmed with the seller before buying. GST and delivery may be extra.

## Chosen layout (5 Nov)

One base station at the **centre of each of the 4 walls**, facing the arena
centre. The cage is 6 x 6 x 6 m, built from 2020 aluminium extrusion.

**Height: 3.5 m from the floor (2.5 m below the top), tilted 30 degrees down.**
A simple coverage estimate (150 x 110 degree field of view, 5 m usable range,
deck needs the base station at least 10 degrees above its horizon, no
occlusion) for the flight volume inside the geofence (floor to 2.5 m):

| Height | Tilt | Seen by 2 or more | Seen by none |
|---|---|---|---|
| 3.0 m | 30 deg | 96 % | 0.1 % |
| 3.5 m | 25 deg | 93 % | 0.9 % |
| 3.5 m | 30 to 40 deg | 99 % (100 % at 6 m range) | 0 % |

Check it with the coverage planner page from the hardware project
(https://claude.ai/artifact/DptfdgdQzGGmhbk4BnT1cK), then confirm on the floor
with `python -m scripts.lh_volume_map`.

**Watch out: the middle of a 6 m top rail is the softest point of the cage.**
A 2020 rail spanning 6 m sags and shakes most at mid-span, so a base station
hung from there moves with it, and a 2.5 m hanging bar adds its own sway.
Recommended: a **full-height post at the centre of each wall**, bolted to the
top rail and to the bottom rail (or floor), with the base station clamped to it
at 3.5 m. Fixed at both ends, the post is stiff, and it also props up the top
rail. If the posts are not possible, hang the 2.5 m bar but brace it with a
diagonal piece back to the top rail, and expect to redo the geometry more often.

### BOM, recommended: full-height wall-centre posts

| Item | Qty | Indicative price | Note |
|---|---|---|---|
| 2020 aluminium profile, cut to the cage's inside height (about 6 m) | 4 | about ₹210 to ₹280 per m from profile dealers, so about ₹5,000 to ₹6,700 | Robu sells 2020 only up to 1.5 m; buy 6 m lengths from an aluminium profile dealer |
| 90 degree corner bracket for 2020 with M5 bolts and T-nuts | 16 | check | 2 at the top and 2 at the bottom of each post |
| M5 sliding T-nuts for 2020, pack of 10 | 5 packs | check (Robu EasyMech) | brackets and base station plates |
| M5 x 10 mm bolts | 50 | check | |
| Camera ball head, 1/4 inch screw | 4 | check | gives the 30 degree tilt |
| Small plate or bracket with a 1/4 inch hole, fixed with 2 T-nuts | 4 | check | holds each ball head on its post at 3.5 m |
| Extension cords and cable ties | 4 | check | mains power at each wall centre |

### BOM, if hanging: 2.5 m drops with a diagonal brace

| Item | Qty | Indicative price | Note |
|---|---|---|---|
| 2020 aluminium profile, 2.5 m | 4 | about ₹2,100 to ₹2,800 for 10 m | two 5 m lengths cut in half, or cut from 6 m lengths |
| 2020 aluminium profile, 1 m (diagonal braces) | 4 | Robu ₹489 each | |
| 90 degree corner bracket for 2020 | 8 | check | 2 where each drop meets the top rail |
| Angle connector or joining plate for the brace ends | 8 | check | brace from about 1 m down the drop back to the top rail |
| T-nuts, bolts, ball heads, plates, cords | as in the table above | | |

---

The sections below are the earlier general notes and options.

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
