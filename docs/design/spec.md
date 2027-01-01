# Production design spec

![Car](../img/car_hero.png)

**Status: every part is modelled and checked in CAD. Nothing here has been printed or bench-tested on hardware yet.** Loads, masses, gear efficiency and spring rates are hand or script estimates. Dimensions live in [`cad/rc_cad/params.py`](../../cad/rc_cad/params.py); that file wins if the two disagree.

## 1. Idea

One calm warm-white cabin and a small white nose on a dark charcoal chassis. **Orange is only an accent:** shock springs, thin wheel rings, the battery strap, and the rear half-shaft retention clips. The buggy character comes from big 100 x 44 mm crawler tires, exposed front double wishbones, open shock hoops, visible springs and an exposed rear live-axle gearbox, not from decoration. No logos, fake vents or stickers.

![Low front view](../img/car_low.png)

| | |
|---|---|
| Wheelbase / track | 260.0 / 210.0 mm (front axle `x = +125.0`, rear axle `x = -135.0`) |
| Length x width x height | 370.00 x 256.00 x 120.23 mm |
| Tires | 100 x 44 mm on 72 mm rims (front & rear); fallback 88 x 40 mm (`RC_TIRE=88x40`) |
| Ground clearance (static / +14 mm bump) | Chassis skid 27.60 / 13.60 mm (tub 30.0 mm rest); rear gearbox pod 37.00 / 34.25 mm |
| Drivetrain | RWD live axle: 1x 1218 right-angle N20 (3 V, 30 RPM) + 2-stage PETG step-up gearbox (`32x16` 4.00:1 default) |
| Front corners | Free-wheeling double wishbone on 2x 6804Z (20 x 32 x 7 mm) steel ball bearings |
| Mass | Target 1.25 kg (`MASS_TARGET`), limit < 1.40 kg; **estimate 1398.7 g**, see section 14 |
| Top speed (no-load, 100 mm tires) | 0.628 m/s (`32x16`, 120 RPM); 0.436 m/s (`30x18`); 0.926 m/s (`34x14`) |
| Fasteners | 59 total, 100% M3 button-head (zero M2, single 2.0 mm hex key) |

## 2. Frames

- **Corner:** X forward, Y outboard, Z up, origin at the wheel centre at static ride.
- **Front axle:** X forward, Y left, Z up, origin on the car centreline at the front axle (`x_car = +125.0`).
- **Rear frame:** X forward (toward the tub), Y left, Z up, origin at the rear live-axle static centre (`x_car = -135.0`). **No 180-degree flip:** `+X` is forward in both the front and rear frames.
- **Car:** X forward, Y left, Z up, origin at the centre of the tub (tub-to-module seams at `x_car = +-80.0`).

Front `front_upright`, `spindle_cap`, `c_hub`, `front_rim`, `front_hub_cap` and `tie_rod` are shared left and right. Front wishbones come in mirrored STLs so every outer wishbone and shock screw head faces toward the cabin and the blind ear faces outward. All four corners share the exact same `shock_rod`, `shock_tube`, `shock_spring`, `tire` and `rim_ring` STLs. At the rear, `rear_trailing_arm_left/right` are mirrored across XZ, and `rear_half_shaft_left` (96.6 mm) and `rear_half_shaft_right` (120.0 mm) differ in length because the output spool is offset to `REAR_AXLE_SPLIT_Y = +11.70 mm`.

## 3. Architecture

1. **Tub**, 159.4 mm long (`TUB_HALF_X = 79.7`), one piece, widened across the central battery bay to **103.0 mm outer / 99.0 mm inner** width at `x = 0` (`98.0 / 94.0 mm` at `x = +-42 mm`) for generous 4S holder and side-wiring room while tapering smoothly back to `72.0 mm` (`+-36.0 mm`) at `x_car = +-80.0` so both module dovetail seams stay flush. No joint at mid-car where bending is highest.
2. **Front axle module** (`front_module`, `front_shock_deck`, `front_skid_plate`, `servo_lid`): two transverse ribs, rack tunnel, captive upper/lower wishbone journals closed by the deck and skid, open side hoops so the SG90 lifts straight out, and a 45-degree white nose cowl.
3. **Rear live-axle chassis module** (`rear_module`, `rear_shock_deck`, `rear_skid_plate`, `rear_bumper_clip`): shifted 10 mm rearward (`REAR_AXLE_X = -135.0`, 55 mm aft of the tub seam) to house the trailing-arm bay. Twin overhead bridge spars (`|Y| = 29.0..35.5`, `Z = 33.0..41.0`) leave `|Y| < 29.0` completely open for the swinging gearbox pod, while outboard clevises at `(48.0, +-50.0, -4.0)` carry the trailing arms and `rear_shock_deck` carries open shock hoops flush with the 70.0 mm roof peak.
4. **Swinging rear live-axle unit:** `rear_gearbox_body` + independently removable `rear_gearbox_cover`, 1218 right-angle N20 motor, 3-gear 2-stage step-up train, bolted keyed left/right `rear_trailing_arm` axle tubes with 12 mm greased PETG bushings, and two horizontally-printed hex half-shafts driving locked-spool rear rims.
5. **Shell**, one piece, white, non-structural, removed without tools via front tongues and rear snap fingers.
6. **TPU bumpers** at both ends (same STL, rotated 180 degrees about Z at the rear), 5 mm ahead of the 50 mm tire radius so a bumper hits a flat wall first. Both slide on from below onto a T-rail and are retained by `front_skid_plate` (front) and `rear_bumper_clip` (rear).

### Key architectural decisions

| Question | Choice | Why |
|---|---|---|
| Drivetrain | **RWD live axle, 1x 3 V 30 RPM N20 + 2-stage PETG step-up** | Built around the available 1218 right-angle 3 V 30 RPM brass worm gearmotor; 2-stage step-up lifts 30 RPM to usable buggy speed (83–177 RPM) with swappable presets in one housing |
| Rear suspension | **Trailing-arm live axle with planar XZ shocks** | Eliminates printed CV joints/dogbones (unreliable in PETG at small scale), keeps shock eyes strictly parallel to Y (zero binding), and reuses the exact front shock STLs |
| Front corners | **Free-wheeling on 2x 6804Z (20 x 32 x 7 mm) steel bearings** | Eliminates front bushing drag so the single rear motor does not fight front rolling resistance; removes all M2 motor-cap screws and makes `front_upright` solid and Z-symmetric |
| Gear ratio flexibility | **Fixed `CD = 24.0 mm`, `Z_sum = 48` invariant** | Three presets (`30x18`, `32x16`, `34x14`) swap into the exact same gearbox pod and cover by changing only 3 gear STLs |
| Rear drive axle | **Two-piece horizontal 7 mm hex half-shafts + vertical 12 mm sleeves** | Fits the 170 mm A1 mini bed, aligns PETG layer fibers along the bending/torsion axis, and gives smooth round 0.12 mm layer bearing journals inside 12.30 mm greased PETG bushings |
| Fasteners | **100% M3 button-head (59 screws, zero M2)** | Replacing front in-wheel motor caps with 6804Z + `spindle_cap` removes the last 8x M2x8 screws; one 2.0 mm hex key builds and services the entire car |
| Wheelbase | **260 mm** (+10 mm rear bay vs 250 mm) | Gives the swinging gearbox pod clearance from both the tub bulkhead (`+51.0`) and rear prow (`-26.5`) across full droop to solid bottom-out without modifying the tub or shell |
| Tire size | **100 x 44 mm** (`88 x 40 mm` fallback) | Crawler proportion and ground clearance; `RC_TIRE=88x40` saves ~60 g and adds +13.6% tractive force on the exact same rims |

## 4. Printed parts

All **54 printable STLs** (47 unique on-car parts = 74 printed parts on the car, plus 7 test fixtures) fit the Bambu Lab A1 mini (`<= 170 x 170 x 170 mm` **including a 5 mm brim**). STLs are already in print orientation.

Structural PETG parts use 3 walls (1.2 mm skin) and 15% infill; light parts (`tire`, `rim_ring`, `shell`, `bumper`, `servo_lid`, `signal_sled`, `power_sled`) use 2 walls (0.8 mm) and 10% infill; drivetrain, spring and rod parts marked **100% infill** print solid.

| Part | Qty | Material | Print orientation & notes |
|---|---|---|---|
| `front_upright` | 2 | PETG, charcoal | Inboard face down, no support; solid Z-symmetric spindle (L & R identical) |
| `spindle_cap` | 2 | PETG, charcoal | Outboard face down, 100% infill, no support |
| `front_rim` | 2 | PETG, charcoal | Outboard face down; support under central bearing housing only |
| `front_hub_cap` | 2 | PETG, charcoal | Outboard face down, no support |
| `rim_ring` | 4 | PETG, orange | Outer face down, 2 walls / 10% infill |
| `tire` | 4 | TPU, black | Inboard side down, no support, 2 walls, 10% infill |
| `c_hub` | 2 | PETG, charcoal | On its `+X` face; small support under fork ends |
| `lower_arm`, `lower_arm_mirrored` | 1 each | PETG, charcoal | Flat |
| `upper_arm`, `upper_arm_mirrored` | 1 each | PETG, charcoal | Flat |
| `shock_rod` | 4 | PETG, charcoal | Lying on its flat, 100% infill |
| `shock_tube` | 4 | PETG, charcoal | Standing, mouth down |
| `shock_spring` | 4 | TPU, orange | Flat, 100% infill, walls only |
| `tie_rod` | 2 | PETG, charcoal | Flat, 100% infill |
| `rack`, `peg_carrier`, `horn_adapter` | 1 each | PETG, charcoal | Flat (`peg_carrier` and `horn_adapter` flipped top-down) |
| `saver_spring` | 1 | TPU, orange | Flat, 100% infill |
| `gear_stage1_drive` | 1 | PETG, charcoal | `-Y` face down (0.35 mm bottom chamfer), 100% infill |
| `compound_laygear` | 1 | PETG, charcoal | `+Y` (big gear) face down, zero overhangs, 100% infill |
| `gear_stage2_output` | 1 | PETG, charcoal | `-Y` spool face down, 100% infill |
| `rear_gearbox_body` | 1 | PETG, charcoal | Right outer face (`-Y`) down, no support |
| `rear_gearbox_cover` | 1 | PETG, charcoal | Outer (`+Y`) face down |
| `rear_trailing_arm_left`, `rear_trailing_arm_right` | 1 each | PETG, charcoal | Flat (axle tube horizontal for continuous bending fibers) |
| `rear_half_shaft_left` | 1 | PETG, charcoal | Flat horizontally (96.6 mm), 100% infill |
| `rear_half_shaft_right` | 1 | PETG, charcoal | Flat horizontally (120.0 mm), 100% infill |
| `rear_axle_sleeve` | 2 | PETG, charcoal | Standing vertically, 0.12 mm layers, 100% infill |
| `rear_bushing` | 2 | PETG, charcoal | Standing vertically, 0.12 mm layers, 100% infill (+ spares) |
| `rear_axle_clip` | 2 | PETG, orange | Flat on its 2.3 mm face, 100% infill; snaps into axle-tube neutral-axis slot |
| `rear_rim` | 2 | PETG, charcoal | Outboard face down; support under central hub only |
| `rear_hub_washer` | 2 | PETG, charcoal | Flat, 100% infill |
| `front_module` | 1 | PETG, charcoal | Skid side down |
| `front_shock_deck` | 1 | PETG, charcoal | Deck down; supports under shock lugs and hoop feet |
| `front_skid_plate` | 1 | PETG, charcoal | Outer face down |
| `servo_lid` | 1 | PETG, white | On its 45-degree front face, no support (the white nose) |
| `bumper` | 2 | TPU, black | Upside down, 2 walls / 10% infill (front & rear identical) |
| `rear_module` | 1 | PETG, charcoal | Flat on `z = -20.0 mm`, no support |
| `rear_shock_deck` | 1 | PETG, charcoal | Flat on `z = 41.0 mm`, no support (45-deg forward clevis wings) |
| `rear_skid_plate` | 1 | PETG, charcoal | Outer face down |
| `rear_bumper_clip` | 1 | PETG, charcoal | Outer face down |
| `tub` | 1 | PETG, charcoal | Floor down |
| `shell` | 1 | PETG, white | Standing on its tail, 160 mm tall; wide brim, support under the two fingers; 3.4 mm tail bead + slats |
| `battery_strap` | 1 | TPU, orange | On its edge |
| `signal_sled`, `power_sled` | 1 each | PETG, charcoal | Standing on one end, 2 walls / 10% infill |

Test fixtures (not mounted on the car, 7 STLs): `bench_fork`, `coupon_bearing`, `coupon_screw`, `coupon_pivot`, `coupon_spring`, `coupon_saver`, `coupon_gear_mesh`.

PLA is acceptable for the shell and rims but softens in a hot car; do not use metal- or carbon-filled filament near the ESP32-S3 antenna.

## 5. Joints and fasteners

**100% M3 button-head screws and one 2.0 mm hex key (ZERO M2 screws).** Only the bought SG90 keeps its own tiny horn screw. Every threaded joint achieves at least `M3_MIN_ENGAGE = 5.0 mm` in PETG (checked in automated tests).

| Joint | End | How it works | Screws |
|---|---|---|---|
| Front spindle cap | Front | Clamps 6804Z inner race onto `front_upright` | 2x M3x12 |
| Front hub cap to rim | Front | 3 recessed screws per wheel; retains 6804Z outer race | 6x M3x12 |
| Kingpins | Front | Static in `front_upright`; `c_hub` turns on them | 4x M3x12 |
| Tie-rod ends | Front | Threaded into `front_upright` and `rack`; eye turns | 4x M3x12 |
| Front shock deck to module | Front | Also closes upper wishbone captive pivots | 4x M3x12 |
| Front skid plate to module | Front | Closes lower pivots and locks front bumper | 2x M3x12 |
| Servo lid (white nose) | Front | Clamps SG90 ears (ear hole spacing does not matter) | 2x M3x12 |
| Front tub dovetail lock | Front | Two dovetails carry load; screw from below locks slide | 1x M3x12 |
| Front shock eyes | Front | Double shear between lugs (upper & lower) | 4x M3x20 |
| Front wishbone to C-hub | Front | One pin through both arm ears, threaded into far blind ear | 4x M3x30 |
| Rear gearbox cover | Rear | 4 perimeter screws; cover comes off without removing arms | 4x M3x12 |
| Rear shock deck to module | Rear | Vertical bolts into twin overhead bridge spars | 4x M3x12 |
| Rear skid plate to module | Rear | Protects rear bulkhead and trailing-arm clevis base | 2x M3x12 |
| Rear bumper clip to module | Rear | Locks rear TPU bumper onto T-rail | 2x M3x12 |
| Rear tub dovetail lock | Rear | Identical dovetail joint to front module | 1x M3x12 |
| Trailing-arm pod flanges | Rear | 2 bolts per side into `rear_gearbox_body` (independent of cover) | 4x M3x20 |
| Trailing-arm forward pivots | Rear | Horizontal Y-axis bolts through `rear_module` clevises | 2x M3x20 |
| Rear shock eyes | Rear | Double shear, Y-axis coaxial with trailing-arm pivot | 4x M3x20 |
| Rear wheel to half-shaft | Rear | Single recessed screw through `rear_hub_washer` (14.85 mm into hex shaft) | 2x M3x20 |
| Gearbox compound layshaft | Rear | Double-shear through-bolt supported in cover and body boss (11.85 mm thread) | 1x M3x30 |
| Shock bayonet, rim rings, bumpers, sleds, strap, shell | Both | Bayonet, snap, slide or hook | 0 |
| **Front subtotal** | | **25x M3x12, 4x M3x20, 4x M3x30** | **33** |
| **Rear subtotal** | | **13x M3x12, 12x M3x20, 1x M3x30** | **26** |
| **Total** | | **38x M3x12, 16x M3x20, 5x M3x30** | **59** |

- **Two front service openings:** a 3.6 mm radial hole through `front_rim` and `tire` (in a tread gap) reaches both kingpins; a slot in `upper_arm` reaches the inner tie-rod screws at `SERVICE_RACK = 5.0 mm`. Both are for tightening only (key fits, screw head does not).
- **Tire & orange ring:** hollow 1.2 mm TPU carcass with internal ribs and 12 staggered 6 mm lug pairs per side. The rim's centre groove locates it axially; six barbed legs of the orange `rim_ring` key tire to rim and cover the outer bead.
- **Tub dovetails:** the tub drops vertically onto both modules; weight and landing loads press against closed dovetail roofs, not the two M3x12 lock screws.
- **Shock bayonet:** pass `shock_rod` through `shock_spring`, push into `shock_tube` at 90 degrees, compress ~3 mm and twist. Once both eyes are bolted, it cannot untwist.

## 6. Step-up gearbox and RWD drivetrain

![Rear 2-stage step-up gearbox (open)](../img/gearbox_open.png)

![Rear 2-stage step-up gearbox (cross-section)](../img/gearbox_section.png)

### Motor and 3-shaft layout

The car is propelled by a single bought **1218 right-angle brass-gearbox N20** (`JL-N20-3V-12Z-301-43-C`, nominal **3.0 V**, **30 RPM** no-load; `MEASURE` real unit). Its 12 x 10 x 18 mm brass housing and 15 mm N20 can slide forward-down (`MOTOR_TILT_DEG = -12 deg`) into an open-mouth pocket in `rear_gearbox_body`, locating on its 5.0 mm brass boss and extending its 3.0 mm D-shaft (2.5 mm flat, 10.0 mm long) across the Stage 1 bay. Once bolted on, `rear_gearbox_cover` traps both the motor can (via an integral stop finger that clears the central wire terminals) and the Stage 1 gear hub (`0.25 mm` axial play).

All three shaft axes lie in the rear-frame XZ plane with exact trigonometric center distances `|L - O| = |M - L| = 24.000 mm`:

| Shaft | Coordinates `(X, Z)` mm | Role |
|---|---|---|
| Output axle `O` | `(0.00, 0.00)` | Rear live-axle centreline (`gear_stage2_output` spool) |
| Layshaft `L` | `(18.39, 15.43)` | `GEAR_LAY_ANGLE_DEG = 40.0 deg` from `O`; `compound_laygear` runs on M3x30 pin (`3.25 mm` bore) |
| Motor shaft `M` | `(2.33, 33.26)` | `GEAR_MOT_FROM_LAY_DEG = 132.0 deg` from `L`; `gear_stage1_drive` on N20 D-shaft (`7.75 mm` hub engage) |

The pod is symmetric about `Y = 0` (`POD_Y = (-16.30, +16.35)`, 32.65 mm total width):

- `Y = -16.30..-14.10`: right outer wall (2.20 mm)
- `Y = -14.10..-3.80`: 1218 motor pocket (10.30 mm)
- `Y = -3.80..-1.80`: internal bulkhead (2.00 mm) with 5.40 mm locating bore/slot
- `Y = -1.80..+5.70`: Stage 1 cavity (7.50 mm; gears span `-1.55..+5.45`, hub ends at `+6.20`)
- `Y = +6.45..+13.95`: Stage 2 cavity (7.50 mm; gears span `+6.70..+13.70`)
- `Y = +13.95..+16.35`: removable `rear_gearbox_cover` (2.40 mm; clears the left trailing-arm flange bosses that extend to `+16.35`)

### Involute spur gears and swappable presets

Every gear uses module `m = 1.0 mm` (1.42 mm pitch tooth thickness, ~3.6 walls on a 0.4 mm nozzle), `20 deg` pressure angle, `7.0 mm` face width, `0.15 mm` FDM circular backlash, and a `0.35 mm` bottom chamfer for elephant's-foot relief. Because every preset preserves `Z_drive + Z_driven = 48` and zero-sum profile shift (`x_drive + x_driven = 0`), **all three presets drop into the exact same gearbox pod and cover** (`CD = 24.000 mm`, `1.0 mm` radial tip clearance around the largest 34T gear):

| `RC_GEAR` | Alias | Stage teeth (x2) | Profile shift `(x_drive, x_driven)` | Step-up ratio | No-load axle RPM | Speed on 100x44 | Speed on 88x40 | Min spool wall |
|---|---|---|---|---|---|---|---|---|
| `30x18` | `torque` | 30T -> 18T | `0.00, 0.00` | **2.78:1** | 83.3 RPM | 0.436 m/s | 0.384 m/s | 1.79 mm |
| `32x16` | `default` | 32T -> 16T | `0.00, 0.00` | **4.00:1** | 120.0 RPM | 0.628 m/s | 0.553 m/s | 1.79 mm |
| `34x14` | `speed` | 34T -> 14T | `-0.20, +0.20` | **5.90:1** | 176.9 RPM | 0.926 m/s | 0.815 m/s | 1.74 mm |

### Two-piece printable half-shafts and rear bushings

- `gear_stage2_output` includes an integral 12.0 mm OD collar (`Y = +5.70..+17.70`) broached with a `7.30 mm` AF hex socket (`REAR_AXLE_HEX_AF = 7.0 mm` + `0.15 mm/side`).
- Two horizontally-printed PETG hex half-shafts meet inside the spool at `REAR_AXLE_SPLIT_Y = +11.70 mm` (`0.10 mm` split gap, **6.0 mm** hex engagement per side): `rear_half_shaft_left` (96.6 mm) and `rear_half_shaft_right` (120.0 mm).
- Near each wheel, a vertically-printed `rear_axle_sleeve` (12.0 mm OD, 7.20 mm AF bore, 0.12 mm layers) slides onto the hex shaft and runs inside a greased `rear_bushing` (12.30 ID x 18.0 OD x 10.0 L) pressed into the trailing-arm boss at `|Y| = 89.0..99.0 mm` (11.0 mm cantilever to wheel centre `|Y| = 105.0 mm`).
- Outboard of the 14.5 mm thrust collar (`|Y| = 99.15..100.35`, 0.15 mm axial play), an integral **12.0 mm AF drive hex** (`|Y| = 100.35..108.35`, 8.0 mm engagement) locks into `rear_rim`. A single recessed M3x20 screw through `rear_hub_washer` threads 14.85 mm into the half-shaft.
- **Positive axial retention (`rear_axle_clip`):** each half-shaft carries a recessed `5.6 mm` diameter x `2.6 mm` wide groove at `|Y| = 71.7..74.3 mm` (outer envelope stays inside `7.0 mm` AF so `rear_axle_sleeve` slides right over it). Once seated, an orange PETG `rear_axle_clip` snaps in from behind (`-X`) through a `3.0 mm` neutral-axis slot in the axle tube (keeping the top/bottom bending fibers unbroken), letting the shaft spin freely while positively preventing either rear wheel or half-shaft from pulling outward.

### Tractive effort, drag and worm-gear protection

A 30 RPM 1218 brass worm N20 typically stalls around **350–500 Nmm** (3.5–5.0 kg.cm — **unmeasured, verify on the bench**). Assuming greased 2-stage PETG spur efficiency `eta ~ 0.77` (`0.88^2`), total car weight `13.65 N` (55% rear = `7.51 N`), rear greased bushing drag (`mu = 0.10–0.20` at `r = 6.0 mm`) = `0.09–0.18 N` at the 50 mm tread, front 6804 rolling drag `< 0.02 N`, and tire rolling resistance (`Crr = 0.03–0.05`) = `0.41–0.68 N`:

| Preset | Axle stall torque (est.) | Stall tractive force (100 / 88 mm) | Est. continuous pull at ~45% stall (100 mm) | Margin over ~0.5–0.9 N rolling + bushing drag |
|---|---|---|---|---|
| `30x18` (2.78:1) | 97–139 Nmm | 1.94–2.77 N / 2.20–3.15 N | 0.87–1.25 N | Comfortable on flat floor and gentle ramps |
| `32x16` (4.00:1) | 67–96 Nmm | 1.35–1.93 N / 1.53–2.19 N | 0.61–0.87 N | Tight if real motor is at the low end; bench pull test decides |
| `34x14` (5.90:1) | 46–65 Nmm | 0.91–1.31 N / 1.04–1.48 N | 0.41–0.59 N | Smooth hard floor only, or pair with `88x40` tires |

> [!WARNING]
> **Self-locking brass worm stage:** the 1218 worm reduction is non-backdrivable. Slamming the motor to short-brake (`IN1=1, IN2=1`) or reversing at speed dumps full chassis inertia straight into the PETG spur teeth. Firmware **must** run fast-decay coast mode (`IN1=PWM, IN2=0`, idle `0, 0`), cap deceleration slew rate to `<= 250 %/s` (`>= 400 ms` from 100% to 0%), and hold 0% duty for `>= 250 ms` before reversing.

## 7. Front 6804 free-wheel corner

![Front 6804 corner section](../img/front_corner_section.png)

Replacing the front in-wheel motors and PETG bushings with two bought **6804Z / 6804ZZ** steel ball bearings (`20 x 32 x 7 mm`) removes almost all front rolling drag and cuts 8x M2x8 screws from the bill of materials.

- **Bearing placement:** `Y = +1.0..+8.0 mm` in the corner frame (`FRONT_BRG_Y0 = 1.0`), preserving `>= 2.9 mm` clearance between `front_rim` and `c_hub` at full steering lock and full droop.
- **Race isolation (checked by `test_bearing_6804_race_isolation`):**
  - Stationary inner-race clamp: `front_upright` journal (`19.95 mm` OD, `SEAT_CLEAR = 0.05 mm`) stops `0.15 mm` short of `Y = 8.0` so `spindle_cap` (`22.8 mm` OD, 3.0 mm thick, 1x M3x12 center screw) always clamps the steel inner race against the `22.8 mm` inboard shoulder (`<= 23.8 mm` nominal inner-race OD). Radial gap to the outer race is `>= 0.4 mm`; metal shields are never touched.
  - Rotating outer-race capture: `front_rim` (`32.05 mm` bore, `29.2 mm` ID inboard lip `>= 28.2 mm` outer-race ID, `44.8 mm` housing OD) and `front_hub_cap` (3x M3x12 on `R = 19.55 mm` bolt circle, outer-race retention spigot `Y = 8.0..10.5`, inner clearance pocket `25.0 mm` ID x `Y = 13.7 mm`) capture only the outer race and stay `>= 1.05 mm` clear of the stationary `spindle_cap` and its M3 button head.
- **Single-STL symmetry:** `front_upright` is solid and Z-symmetric, so one STL fits left and right corners.

## 8. Suspension kinematics

### Front double wishbone

Hardpoints in the front axle frame, `+Y` (left) side, at static ride. Wheel centre is at `y = 105.0`, kingpin at `y = 95.0`:

| Point | x | y | z |
|---|---|---|---|
| Lower arm inner / outer | +-21.7 / +-15.25 | 20.0 / 71.0 | -16.0 / -18.0 |
| Upper arm inner / outer | +-21.7 / +-15.25 | 27.0 / 71.0 | +15.0 / +18.0 |
| Shock lower / upper | 0.0 | 56.0 / 31.0 | -9.0 / +58.0 |
| Tie rod inner / outer | -15.5 / -20.0 | 28.0 / 86.0 | +3.0 / +5.0 |

Travel is `+14.0 mm` bump and `-7.0 mm` droop:

| Wheel (mm) | Camber | Bump steer | Shock length (mm) | Motion ratio (shock / wheel) |
|---|---|---|---|---|
| -7.0 | +1.00 deg | -0.29 deg | 76.03 | 0.646 |
| 0.0 | 0.00 deg | 0.00 deg | 71.51 | 0.644 |
| +5.0 | -0.83 deg | 0.00 deg | 68.30 | 0.643 |
| +10.0 | -1.76 deg | -0.15 deg | 65.09 | 0.641 |
| +14.0 | -2.61 deg | -0.37 deg | 62.53 | 0.637 |

### Rear live-axle trailing arm

The rigid live axle swings about a Y-parallel hinge axis at `REAR_PIVOT_XZ = (48.0, -4.0)` (`REAR_ARM_LEN = 48.17 mm`) in twin clevises at `|Y| = 50.0 mm`. Lower shock eyes sit on top of the trailing arms at `(17.5, +-50.0, 1.0)` and upper eyes in `rear_shock_deck` at `(50.5, +-50.0, 64.5)`. Because both shock eyes are coaxial with the Y-axis pivot in the `|Y| = 50.0` plane, the shocks move strictly in XZ with **zero angular binding** and reuse the **exact front shock STLs**:

| Rear wheel (mm) | Live-axle pitch | Axle X shift (mm) | Shock length (mm) | Shock tilt from vertical | Motion ratio (shock / wheel) |
|---|---|---|---|---|---|
| -7.45 (droop stop) | -8.87 deg | -0.04 | 76.00 | 26.08 deg | 0.580 |
| -7.00 | -8.33 deg | -0.07 | 75.74 | 26.17 deg | 0.582 |
| 0.00 (static) | 0.00 deg | 0.00 | 71.56 | 27.46 deg | 0.612 |
| +5.00 | +6.01 deg | +0.68 | 68.44 | 28.17 deg | 0.637 |
| +10.00 | +12.13 deg | +1.91 | 65.19 | 28.66 deg | 0.665 |
| +14.00 (bump) | +17.18 deg | +3.32 | 62.48 | 28.87 deg | 0.691 |
| +17.80 (solid stop) | +22.15 deg | +5.05 | 59.80 | 28.86 deg | 0.719 |

The trailing-arm geometry gives a mild progressive rising rate (`0.580` at droop to `0.691` at bump).

### Whole-car clearances (automated CAD tests)

- **Overlap, whole car:** zero overlaps above `0.05 mm^3` across all **11 poses** (`rest`, `steer_left/right`, `bump`, `bump_left/right`, `droop`, `droop_left/right`, `nose_down`, `tail_down`), with every screw and electronics envelope in place. At rack overtravel (`+-8.4 mm`) only the outer `front_upright` meets its `c_hub` stop pad.
- **Wheel-to-body clearance:** `>= 3.0 mm` across all 11 poses (front turning wheel clears body/deck/bumper by ~25 mm; rear wheels do not steer and stay well outboard of `|Y| = 65 mm`).
- **Moving-part-to-body clearance:** `>= 1.5 mm` (`GAP_MOVING`) across all 11 poses (the single non-swinging exception is the front lower-arm journal end face behind the front bumper, constrained to `0.3 mm` axial play by the ribs).
- **Rear pod bay clearance:** across `-7.45 mm` droop to `+17.8 mm` solid bottom-out, the pitching gearbox pod + motor clears the rear prow (`-26.5`) by `> 1.5 mm`, the front tub flange (`+51.0`) by `> 0.5 mm`, the twin overhead spars (`|Y| = 29.0`) by `> 10 mm`, and stays below the `70.0 mm` roofline at `+14 mm` bump.
- **Ground clearance:** chassis skid stays at `27.60 mm` static / `13.60 mm` at `+14 mm` bump (shocks reach solid stop before the skid hits flat ground); rear live-axle gearbox pod stays at `37.00 mm` static / `34.25 mm` at `+14 mm` bump.

The TPU spring is modelled closing evenly without lateral bulge; check tie-rod-to-spring (`1.55 mm` at stop) and upper-arm-to-spring (`1.9 mm` at droop) on the first printed front axle.

## 9. TPU shock

![Shock at rest, cut open, and its three parts](../img/shock.png)

**Form:** four stacked ovals in one flat-printed orange TPU part (`shock_spring`, `SPRING_FREE = 31.0 mm`, `SHOCK_TUBE_MOUTH = 40.5 mm`), guided by a PETG `shock_rod` and `shock_tube`. Leaves bend within a print layer rather than peeling layers apart. Gaps of `2.6, 3.2, 3.9, 4.5 mm` (`14.2 mm` total closing, `0.5 mm` preload at droop) close progressively. All four corners use identical STLs.

**Load:** estimated unsprung mass is ~284 g front + ~326 g rear live axle, leaving ~**781 g sprung** (~1.92 N per corner at rest):

- Front shock force at rest: `1.92 / 0.644 = 3.0 N` -> `4.4 mm` closing (design static closing `4.5 mm` + `0.5 mm` preload = `5.0 mm` from free)
- Rear shock force at rest: `1.92 / 0.612 = 3.1 N` -> `4.6 mm` closing (design static closing `4.44 mm` + `0.5 mm` preload = `4.94 mm` from free)
- Spring rate with `E = 25 MPa` and `SPRING_T = 2.1 mm`: **0.68 N/mm**
- Wheel rate: `0.28 N/mm` front, `0.25 N/mm` rear (~5.5–6 Hz ride frequency)
- Force just before going solid: ~11 N; peak leaf strain ~18%

**TPU modulus is the largest mechanical unknown.** Stiffness scales roughly with `E * t^3`, so **`SPRING_T`** tunes the spring. Load `coupon_spring` with 300 g:

| Real E (MPa) | 300 g closes 2.1 mm coupon by | Use `SPRING_T` |
|---|---|---|
| 10 | ~11 mm | `2.8` |
| 25 | ~4.4 mm | `2.1` |
| 67 | ~1.6 mm | `1.55` |

In between: `new t = 2.1 * (closing / 4.4)^(1/3)`. `shock_tube` length follows `SPRING_T`, so always export and reprint both together.

### Impact absorption and TPU caveats

- Each spring stores ~68 mJ before going solid (a flat drop of only **~15 mm**). Beyond that, the stacked ovals compress as a progressive TPU block for `2.7 mm` of shock overtravel before any rigid PETG stop meets.
- Treating TPU block + hollow tires as ~28 N/mm at the wheel (rough estimate), the 160 N design load is reached near a ~0.15 m drop. Treat that as a survival bound, not a rating — **this is not a jumping car**.
- TPU has low damping (expect some bounce), creeps over weeks (ride height can drop 1–3 mm; store on a stand), and softens in heat / stiffens in cold.

## 10. Steering

A rack slides across `front_module`, driven by a shaft-down SG90 servo whose supplied plastic horn sits inside `horn_adapter`.

| | |
|---|---|
| Rack travel / overtravel | `+-7.8 mm` / `+-8.4 mm` |
| Wheel angles at `+-7.8 mm` | `25.1 deg` inner, `20.6 deg` outer |
| True Ackermann (260 mm WB, 210 mm track) | `18.8 deg` outer (~71% Ackermann) |
| Servo travel | `asin(7.8 / 12.0) = 40.5 deg` each way |
| Hard steering stop | `front_upright` against `c_hub` at `22.0 deg` outer (`27.7 deg` inner) |
| Scrub radius | `11.0 mm` (100 x 44 tires) / `10.5 mm` (88 x 40 tires) |

**Force:** at 1391 g total mass (~45% front = `3.07 N` per front wheel, `mu = 0.8`, `11 mm` scrub), scrub torque is `27 Nmm`; doubled for tire twist over an 18 mm arm for two wheels gives **6.0 N** (`6.7 N` at 50/50 weight split). A nominal 1.5 kg.cm SG90 supplies `12 N` at the 12 mm peg — adequate only if the rack slides freely.

**Servo saver:** `saver_spring` sits preloaded by `4.36 mm` between `rack` and `peg_carrier`. From [`springs.py`](../../cad/rc_cad/springs.py) (`E = 25 MPa`), rate is **2.37 N/mm**, holding up to **10.3 N** before giving `5.0 mm` to **22.2 N** solid. **Margin is thin:** if TPU relaxes by a third under preload, holding force falls to ~6.9 N (close to standstill steering load; rolling steering needs less). A hard kerb impact (~110 N) closes the saver and back-drives the servo until the hub stop catches it. Tune with `SAVER_T` by standing `coupon_saver` on end under 1 kg:

| Real E (MPa) | 1 kg closes 2.4 mm coupon by | Use `SAVER_T` |
|---|---|---|
| 15 | ~3.4 mm | `2.9` |
| 25 | ~2.0 mm | `2.4` |
| 40 | ~1.3 mm | `2.0` |
| 67 | ~0.8 mm | `1.6` |

Reprint `rack` and `peg_carrier` with `saver_spring` when changing `SAVER_T`.

**Servo fit & service:** `peg_carrier` is 4.3 mm deep so SG90 clones from 29 to 31 mm overall height keep 2.2–4.2 mm of peg engagement with no shims (still measure height and horn). Undo the two `servo_lid` M3x12 screws and lift the servo straight up; arms, hubs and shocks stay fitted. `SERVO_CLEAR = 0.3 mm/side` also admits an MG90S.

## 11. Strength checks

Assumed PETG strength: **45 MPa** within layers, **25 MPa** across layers. Design wheel impact load: `WHEEL_LOAD_DESIGN = 160 N` (~11.7x total car weight).

| Part / joint | Estimate |
|---|---|
| Shock force at 160 N wheel load | 248 N front (`MR = 0.644`); 232–261 N rear (`MR = 0.691` bump / `0.612` static) |
| Front lower arm at shock | `160 * 15 / 180 mm^3 = 13 MPa` (within layers) |
| Front shock hoop, across layers | ~14 MPa (bending 12.8 + tension 1.5) |
| Front 6804 solid spindle (`front_upright`) | 0.7 MPa at journal (`W_b = 779 mm^3`), 1.4 MPa at 22.8 mm root (`W_b = 1164 mm^3`, across layers) |
| Rear live-axle tube (18 OD / 10.5 ID, horizontal) | `160 * 44 / 506 mm^3 = 13.9 MPa` (within layers) |
| Rear trailing-arm beam (8 x 10 mm, horizontal) | `160 * 17.5 / 133 mm^3 = 21.1 MPa` at shock clevis (within layers) |
| Rear 7.0 mm AF hex half-shaft (horizontal) | Bending `26.9 MPa` at bushing exit under 160 N (within layers, reinforced by M3x20 steel core to `|Y| = 93.5 mm`); torsion `2.9 MPa` at 200 Nmm axle stall |
| Step-up spur gears (`m = 1.0`, `b = 7.0 mm`, flat) | Lewis tooth bending `15.1 MPa` on Stage 1 (16T) and `6.6 MPa` on Stage 2 at 500 Nmm motor stall (within layers) |
| Rim barrel (1.2 mm) & spokes | ~21 MPa barrel (34 MPa peak at load patch edge), ~11 MPa spokes (17 MPa peak); inspect after hard landings |
| Tub bending (all 4 wheels at design load) | ~10 MPa |
| Horn peg (shortest servo, 12 N) | ~7 MPa (across layers) |
| Hub post (30 N side load at tread) | `1500 / 150 mm^3 = 10 MPa` |

A hard front side hit should sacrifice a cheap wishbone or C-hub before the module or tub.

## 12. Layout and 3 V / 5 V power

- **Battery bay (centre of tub):** widened to **99.0 mm inner width** at mid-car (`94.0 mm` at `x = +-42 mm`) so any 4S 18650 holder (`78–86 mm` wide) plus side wire bundles drop in with generous breathing room, held down by the orange TPU `battery_strap`. Low ribs stop 45 mm from centre, leaving **4 mm free at each end** (`BATTERY_WIRE`) for tabs and leads; small inter-cell stops locate the nominal holder.
- **Front bay (`signal_sled`):** ESP32-S3 across the car on the upper deck (USB-C ports accessible through the right tub slot), **1x DRV8833** centred on the lower floor with both H-bridges paralleled for the single rear motor.
- **Rear bay (`power_sled`):** 4S BMS, inline 5 A fuse, and 1000 uF 16 V low-ESR bulk capacitor on the floor; **3.2 V motor buck** on the lower shelf (shifted `-Y` away from the rocker switch, with an 8 x 6 mm rear motor-wire exit notch aligned to the tub rear wire slot); **5.0 V logic & servo buck** on the upper shelf; rocker switch in the flat left tub panel.
- **Airflow:** enters through open side windows and exits through the slatted rear tail grille (`>= 400 mm^2`).
- **Voltage protection:** the 4S pack reaches **16.8 V** and must **never** connect directly to DRV8833 VM (10.8 V max). The **3.0 V N20 motor** must **never** be fed from 5 V or 6 V — always from the dedicated 3.2 V motor buck. Full power tree and simplified GPIO pin map live in [`docs/plan.md`](../plan.md).

## 13. Surfaces and colour

Three named radii in `params.py`: `R_LARGE = 8.0 mm` (hoops, windows, plan corners), `R_SMALL = 3.0 mm` (openings, plates, lids, bumpers), and `EDGE = 0.8 mm` (edge breaks). One constant `2.0 mm` shadow gap separates shell and chassis. Every tub opening shares 3 mm corners and 45-degree bevels on one centreline (`OPEN_Z = 0.75 mm`). The white nose repeats the 45-degree windscreen plane of the cabin.

Fasteners are black M3 button-head screws, recessed and symmetric, with none on the shell. The nose hides two front deck screws; three hub-cap screws remain visible on each front wheel, one central washer screw on each rear wheel, and two beside the servo for service.

| Colour | Parts |
|---|---|
| Warm white, matte | `shell`, `servo_lid` (nose) |
| Charcoal | `tub`, front/rear modules, decks, skids, arms, `c_hub`, `front_upright`, `front_rim`, `rear_rim`, gearbox pod/cover/gears/half-shafts, sleds |
| Orange | `shock_spring`, `saver_spring`, `rim_ring`, `battery_strap`, `rear_axle_clip` |
| Black TPU | `tire`, `bumper` |

## 14. Mass estimate

Calculated from CAD solid volumes (`car.py`) using PETG `1.27 g/cm^3`, TPU `1.21 g/cm^3`, 1.2 mm skin + 15% infill (structural), 0.8 mm skin + 10% infill (light parts), and 100% solid for springs, rods, tie rods, spindle caps, gears, half-shafts, sleeves, bushings and washers. A slicer will be more accurate (the surface-skin formula slightly overstates thin walls). `uv run python -m rc_cad.export --files` prints every part.

| Group | Parts included | Mass (g) |
|---|---|---|
| Tires & rings | 4x `tire` (181.9), 4x `rim_ring` (7.7) | 189.6 |
| Rims & caps | 2x `rear_rim` (77.2), 2x `front_rim` (66.1), 2x `front_hub_cap` (14.9), 2x `spindle_cap` (3.0), 2x `rear_hub_washer` (0.5) | 161.7 |
| Front suspension & steering | 2x `c_hub` (21.4), 2x `front_upright` (17.1), 4x wishbones (35.6), 2x `tie_rod` (2.3), rack/carrier/saver/horn (11.3) | 87.6 |
| Shared shocks (all 4) | 4x `shock_spring` (28.1), 4x `shock_tube` (14.0), 4x `shock_rod` (12.2) | 54.3 |
| Rear live axle & gearbox | `rear_gearbox_body` (33.9), `rear_gearbox_cover` (7.8), 3x step-up gears (17.5), 2x trailing arms (36.9), 2x half-shafts (13.4), 2x sleeves (1.7), 2x bushings (3.4), 2x `rear_axle_clip` (0.7) | 115.3 |
| Front & rear chassis modules | `front_module` (52.5), `rear_module` (50.5), `front_shock_deck` (32.1), `rear_shock_deck` (16.6), skids/clip/nose (21.9) | 173.5 |
| Tub, shell, bumpers, sleds & strap | `tub` (87.5), `shell` (46.0), 2x `bumper` (32.5), `power_sled` (12.5), `signal_sled` (7.8), `battery_strap` (4.0) | 190.4 |
| **Printed on-car subtotal** | **47 unique STLs, 74 parts** | **972.6** |
| Fasteners | 59x M3 steel button-head screws (38x M3x12, 16x M3x20, 5x M3x30) | **61.1** |
| Bought parts | 4x 18650 cells (195), holder (30), 1x 1218 N20 motor (14), 2x 6804Z bearings (32), 1x SG90 servo (9), ESP32/DRV8833/BMS/2x bucks (55), wiring/cap/fuse/switch (30) | **365.0** |
| **Total car mass** | | **1398.7** |

Total mass stays under the **1400 g limit** on 100 x 44 mm crawler tires (149 g over the 1.25 kg target, driven mainly by the 100 mm tires, full-length bumpers and wider battery bay). Switching to `RC_TIRE=88x40` saves ~60 g while adding +13.6% tractive force. Keep 3 walls on structural parts and 100% infill on all gears, half-shafts, sleeves, bushings and axle clips.

## 15. Assembly order

[`assembly.py`](../../cad/rc_cad/assembly.py) encodes this exact sequence as executable data. `tests/test_assembly.py` walks through every step and verifies clear insertion paths for rigid parts, screws, and a 60 mm x 2.0 mm hex key (stretching/snapping parts — tires, strap, shell, final snap of rings and sleds — are excluded from rigid path checks).

### Front axle

1. **Front corner.** Fit `c_hub` over `front_upright` from inboard and install both M3x12 kingpins (repeat for both sides). **No wheel yet.**
2. **Front wheel.** Stretch `tire` onto `front_rim` with key holes and ring slots aligned, click in orange `rim_ring`, and press the 6804Z bearing into the rim bore (both sides).
3. **Front shock.** Assemble `shock_rod`, `shock_spring` and `shock_tube` using the 90-degree bayonet twist (both sides).
4. **Steering rack.** Press `saver_spring` into `rack`, then fit `peg_carrier` on top.
5. **Steering servo.** Centre the SG90 electrically **before** fitting its horn into `horn_adapter`.
6. **Front module.** Slide the steering rack sub-assembly into the `front_module` tunnel from the side.
7. **Inner tie-rod screws.** Fit both `tie_rod` inner M3x12 screws now (`front_shock_deck` covers them later).
8. **Front upper arms and deck.** Drop in `upper_arm` and `upper_arm_mirrored`, then bolt on `front_shock_deck` (4x M3x12).
9. **Front bumper.** Slide the TPU `bumper` onto the front T-rail from below.
10. **Front lower arms and skid.** Drop in `lower_arm` and `lower_arm_mirrored`, then bolt on `front_skid_plate` (2x M3x12) to close the lower pivots and lock the bumper.
11. **Front shocks.** Feed each assembled front shock down through the upper-arm window, leaning slightly outward, and bolt upper and lower eyes (4x M3x20).
12. **Front hubs.** Fit each front corner into the wishbone ears with upper and lower pins (4x M3x30), then fit the outer tie-rod screws (2x M3x12).
13. **Front wheels.** Slide each front wheel onto `front_upright`, bolt `spindle_cap` (2x M3x12), and bolt `front_hub_cap` (6x M3x12). **Check that both wheels spin freely with zero drag.**
14. **Servo and lid.** Drop the SG90 unit straight down into the deck pocket and clamp it with the white `servo_lid` (2x M3x12).

### Rear live axle

15. **Rear wheel.** Stretch `tire` onto `rear_rim` and click in orange `rim_ring` (both sides).
16. **Trailing arm.** Press greased `rear_bushing` into the outboard boss of `rear_trailing_arm_left` and `rear_trailing_arm_right`.
17. **Half-shaft.** Slide a greased `rear_axle_sleeve` onto `rear_half_shaft_left` and `rear_half_shaft_right` up to the thrust collar.
18. **Rear shock.** Assemble both rear shocks identically to the front shocks.
19. **Rear gearbox.** Slide the 1218 N20 motor into `rear_gearbox_body`, drop in greased `gear_stage1_drive`, `compound_laygear` and `gear_stage2_output` from `+Y`, and bolt on `rear_gearbox_cover` with the layshaft bolt (1x M3x30) and perimeter screws (4x M3x12).
20. **Rear module.** Prepare `rear_module` on the bench.
21. **Rear bumper and clip.** Slide the second TPU `bumper` (rotated 180 degrees) onto the rear T-rail from below and lock it with `rear_bumper_clip` (2x M3x12).
22. **Rear skid plate.** Bolt `rear_skid_plate` under the front bulkhead of `rear_module` (2x M3x12).
23. **Mount live axle.** Fit the left trailing arm into its clevis (1x M3x20 pivot), drop the assembled gearbox into the bay and bolt it to the left flange (2x M3x20), then fit the right trailing arm to its clevis and right pod flange (1x M3x20 pivot + 2x M3x20 flange).
24. **Install half-shafts.** Slide `rear_half_shaft_left` and `rear_half_shaft_right` (with sleeves) inward through the bushings until both hex ends seat cleanly inside the output spool, then snap both orange `rear_axle_clip` retainers in from behind (`-X`) into the neutral-axis axle-tube slots.
25. **Rear shocks and deck.** Fit both rear shocks into the trailing-arm lower clevises (2x M3x20), then lower `rear_shock_deck` onto the overhead spars and bolt deck (4x M3x12) and upper shock eyes (2x M3x20).
26. **Rear wheels.** Slide each rear wheel onto its 12 mm axle hex, place `rear_hub_washer` in the recess, and secure with 1x M3x20 per side.

### Car

27. **Bays.** Mount the electronics to `signal_sled` (ESP32-S3 + 1x DRV8833) and `power_sled` (BMS, fuse, 1000 uF cap, 3.2 V motor buck, 5.0 V logic buck).
28. **Tub.** Lower `tub` vertically onto the front and rear module dovetails and lock each end with one M3x12 from below (2x M3x12).
29. **Sleds.** Click `signal_sled` and `power_sled` into the tub, route motor/servo/power leads through the wire slots, and snap in the rocker switch from outside.
30. **Battery.** Verify every cell and holder tap with a multimeter before connecting the BMS, drop in the 4S holder, and hook the orange `battery_strap`.
31. **Shell.** Hook the front tongues under the tub rim, then press down the rear until both fingers click into the side windows.

### Service access

| To reach | Remove first |
|---|---|
| Rear step-up gears (ratio swap) | Nothing major: undo 4x M3x12 cover screws + 1x M3x30 layshaft bolt (short end of L-key or undo left upper rear shock bolt), slide `rear_gearbox_cover` `+8.5 mm` in `+Y` and lift straight out (`+Z`). Wheels, trailing arms and tub stay on |
| Front kingpins (tighten) | Nothing: rotate wheel until its radial key hole aligns with the screw |
| Front inner tie-rod screws (tighten) | Nothing: steer to `SERVICE_RACK = 5.0 mm` to expose the screw under the upper-arm slot |
| Front spindle cap | `front_hub_cap` (3x M3x12) |
| Front kingpins or outer tie-rod (replace) | Front wheel (`front_hub_cap` + `spindle_cap`) |
| Steering servo | `servo_lid` (2x M3x12) |
| Rear trailing-arm pivot or lower shock bolt | Corresponding rear wheel (1x M3x20) |
| Front / rear bumper | Front skid plate (2x M3x12; opens lower pivots) / rear bumper clip (2x M3x12) |

## 16. Test prints and go/no-go bench pull test

### Coupons (print first)

| Coupon | Tunes |
|---|---|
| `coupon_screw` | `M3_PILOT`, `PIVOT_PILOT` (M3 pilot holes 2.4–2.8 mm) |
| `coupon_bearing` | `SEAT_CLEAR` (32.00 / 32.05 / 32.15 mm bore rings + 20.00 / 19.95 / 19.85 mm spindle post + M3 pilot) |
| `coupon_pivot` | `JOURNAL_CLEAR` (0.2 / 0.3 / 0.4 mm slots) and `M3_PIVOT` (3.1 / 3.2 / 3.3 mm bores) |
| `coupon_gear_mesh` | `GEAR_BACKLASH` (exact 24.0 mm CD pin plate + snap-off gear pair for the active `RC_GEAR` preset) |
| `coupon_spring` | `SPRING_T` (real shock spring loaded with 300 g) |
| `coupon_saver` | `SAVER_T` (double-depth saver spring loaded with 1 kg) |

### Go/no-go gate: rear gearbox bench pull test

Before printing the modules, decks, tub or shell, assemble the rear live-axle gearbox (`32x16` default preset), greased PETG gears, greased 12 mm bushings/sleeves, the real **JL-N20-3V** motor powered from the **3.2 V** buck + paralleled DRV8833, and one 100 x 44 mm rear wheel.

Load the rear axle with **688–765 g** (55% rear share of the 1.25 kg target to 1.39 kg estimated mass) using a smooth suspension cord, and measure tractive pull with a strap brake (second cord over the tire tied to a luggage scale on one end and a hanging weight on the other; add weight until the wheel slows to **50–60% of no-load speed**, ~60–72 RPM). **Pull = scale reading minus hanging weight (plus first-cord drag if measured).** Run 60 s each way using soft ramps (never abrupt brake/reverse) and check motor temperature and gear noise.

| Measured bench pull (at 50–60% no-load RPM) | Decision |
|---|---|
| `>= 80 g` (~0.78 N) | **GO** on `32x16` default gears and 100 x 44 mm tires |
| `55–80 g` (~0.54–0.78 N) | **Conditional GO** for flat floor, or switch to `RC_TIRE=88x40` (+13.6% pull, -60 g) |
| `< 55 g` (< 0.54 N) | **Swap gears** to `RC_GEAR=30x18` (torque preset, +44% pull) and re-test before printing chassis parts |

Also build one front 6804 corner on `bench_fork` and confirm zero bearing drag and clean steering stops before printing the remaining parts.

## 17. Risks and open points

1. **Unmeasured 1218 N20 motor torque and current:** real stall torque and stall current of the 3 V 30 RPM brass worm motor are unknown until measured. Weak torque will force `RC_GEAR=30x18` and/or `RC_TIRE=88x40`; the bench pull test gates the entire print.
2. **Self-locking worm gear shock loads:** any firmware bug or bench test that short-brakes or reverses abruptly will shock-load the PETG spur teeth. Always test with coast mode, slew-rate limiting and reversal dwell active.
3. **PETG gear mesh and rear bushing friction:** elephant's foot, dry bushings, or out-of-round seams waste a large share of single-motor torque. Tune with `coupon_gear_mesh`, print sleeves/bushings at 0.12 mm layers, and grease well.
4. **Locked rear spool handling:** a solid rear axle has no differential and will scrub slightly in tight turns on high-grip floors.
5. **TPU modulus, creep and hollow tire behaviour:** `SPRING_T`, `SAVER_T` and `TIRE_WALL`/infill all depend on the real 95A TPU spool. Print one tire before four, and store the car on a stand.
6. **Unmeasured bought parts (`MEASURE`):** 1218 N20 exact dimensions, 6804Z shield recess/fit, SG90 overall height and horn geometry, 4S battery holder size/tabs/wiring, ESP32-S3, DRV8833, BMS, bucks, capacitor, fuse holder and switch.
7. **Tight electronics bays:** ESP32-S3 has 0.2–0.5 mm length margin and the buck shelves fit nominal sizes closely; measure every board before printing `signal_sled` and `power_sled`.
8. **Mass over 1.25 kg target:** estimated mass is `1391.4 g` (under the 1400 g limit, 11% over target). `RC_TIRE=88x40` recovers ~60 g if needed.
9. **Tall shell print stability:** `shell` prints 160 mm tall standing on its tail; use a wide brim (fallback: split at `x = 0` with a deliberate groove).
10. **Steering saver margin and snap fits:** saver margin is thin with 100 x 44 mm tires if TPU relaxes under preload (increase `SAVER_T` if it slips at standstill); shell fingers, rim rings, sled catches and battery strap are hand-calculated only.
11. **Tie-rod screws have no depth stop:** tighten snug, then back off slightly until the rod tilts freely across the full 19-degree range.
