# CAD

```sh
cd cad
uv sync
uv run pytest                                            # full geometry, clearance, gear-mesh and assembly suite
uv run python -m rc_cad.export                           # STL and STEP into build/, renders into docs/img/
uv run python -m rc_cad.export --files                   # only STL, STEP and the mass table
uv run python -m rc_cad.export --images car_hero gearbox_open shock
uv run python -m rc_cad.web                              # generates viewer/model.js for viewer/index.html
```

**Nothing here has been printed yet.** Measure every part marked `MEASURE` in [`params.py`](rc_cad/params.py) (especially the 1218 right-angle N20 motor, 6804Z bearings, SG90 servo, battery holder and electronics boards) before printing the full car.

![Car without its shell](../docs/img/car_open.png)

| File | Contents |
|---|---|
| [`params.py`](rc_cad/params.py) | All shared dimensions, `RC_GEAR` and `RC_TIRE` selectors, `MEASURE` list |
| [`front_corner.py`](rc_cad/front_corner.py) | Front 6804Z free-wheel corner (`front_upright`, `spindle_cap`, `front_rim`, `front_hub_cap`), shared `tire` and `rim_ring`, `bench_fork`, `coupon_bearing` |
| [`gears.py`](rc_cad/gears.py) | 2-stage involute spur gear generator, all 3 `RC_GEAR` presets, `coupon_gear_mesh` |
| [`rear_drive.py`](rc_cad/rear_drive.py) | Live rear axle: gearbox pod and removable cover, trailing arms, hex half-shafts, sleeves, bushings, `rear_axle_clip`, `rear_rim`, `rear_hub_washer`, rear kinematics |
| [`suspension.py`](rc_cad/suspension.py) | Front C-hub, wishbones, steering rack/saver/horn, shared TPU shock (front and rear), rear shock placement, coupons |
| [`chassis.py`](rc_cad/chassis.py) | Front and rear modules, shock decks, skid plates, `rear_bumper_clip`, white nose, bumpers, tub, shell, battery strap, sleds |
| [`car.py`](rc_cad/car.py) | Whole-car assembly, all 59 M3 screws, exploded view, mass estimate |
| [`assembly.py`](rc_cad/assembly.py) | Executable 31-step assembly order with insertion paths and 2.0 mm hex-key reach |
| [`springs.py`](rc_cad/springs.py) | 2D plane-stress FEA stiffness model for the TPU oval springs |
| `export.py` | STL/STEP export and studio renders |
| `web.py` | Mesh and kinematics exporter for the interactive 3D viewer (`viewer/model.js`) |

The tests check that all 54 printed parts (47 unique on-car STLs + 7 test fixtures) are single valid solids and fit the Bambu Lab A1 mini (`<= 170 mm` including a 5 mm brim), that nothing overlaps on the whole car across 11 suspension/steering poses (screws and electronics envelopes included), that wheel-to-body (`>= 3.0 mm`) and moving-part-to-body (`>= 1.5 mm`) clearances hold, that the 6804 bearing races are strictly isolated, that all 3 gear presets mesh without interference across rotation angles, that the orange `rear_axle_clip` positively locks both rear half-shafts axially, and that the [assembly order](../docs/design/spec.md#15-assembly-order) and tool paths are clear. They do not verify real filament strength or print quality beyond hand formulas.

## Gear and tire presets

Single-run overrides via environment variables — no code edits needed:

```sh
# Rear 2-stage step-up gear presets (all share Z_sum = 48 and exact 24.0 mm center distance)
RC_GEAR=30x18 uv run python -m rc_cad.export --files     # alias: torque  (2.78:1,  83.3 RPM)
RC_GEAR=32x16 uv run python -m rc_cad.export --files     # alias: default (4.00:1, 120.0 RPM)
RC_GEAR=34x14 uv run python -m rc_cad.export --files     # alias: speed   (5.90:1, 176.9 RPM)

# Smaller fallback tire (fits the exact same front and rear 72 mm rims; -60 g, +13.6% pull, -6 mm clearance)
RC_TIRE=88x40 uv run python -m rc_cad.export --files
```

- Changing `RC_GEAR` changes only the three gear STLs (`gear_stage1_drive`, `compound_laygear`, `gear_stage2_output`) and `coupon_gear_mesh`. The gearbox housing, cover, motor pocket, trailing arms and half-shafts stay identical.
- Changing `RC_TIRE` changes only `tire`. Both commands overwrite `build/`, so re-export with defaults afterwards if needed.

## Printing order

STL files are exported in print orientation. Quantities, materials, wall/infill settings and supports are listed in the [spec](../docs/design/spec.md#4-printed-parts).

1. **Print all six coupons first.** They tune these parameters in [`params.py`](rc_cad/params.py):

| Coupon | Parameter | What to check |
|---|---|---|
| `coupon_screw` | `M3_PILOT`, `PIVOT_PILOT` | M3 thread bite in PETG (holes 2.4–2.8 mm; zero M2 on the car) |
| `coupon_bearing` | `SEAT_CLEAR` | 6804Z snug bore (32.00 / 32.05 / 32.15 mm) and spindle post (20.00 / 19.95 / 19.85 mm) + M3 pilot |
| `coupon_pivot` | `JOURNAL_CLEAR`, `M3_PIVOT` | Front wishbone journal slots (0.2 / 0.3 / 0.4 mm) and turning M3 bores (3.1 / 3.2 / 3.3 mm) |
| `coupon_gear_mesh` | `GEAR_BACKLASH` | Snap off the test gears and spin them on the exact 24.0 mm CD pin plate (`coupon_gear` alias in `gears.py`) |
| `coupon_spring` | `SPRING_T` | Load with 300 g and use the [table in the spec](../docs/design/spec.md#9-tpu-shock) |
| `coupon_saver` | `SAVER_T` | Stand on end, load with 1 kg and use the [table in the spec](../docs/design/spec.md#10-steering) |

2. **Then build the rear live-axle gearbox and run the [bench pull test](../docs/design/spec.md#16-test-prints-and-gono-go-bench-pull-test).** Print `rear_gearbox_body`, `rear_gearbox_cover`, the three `32x16` gears, both trailing arms, half-shafts, sleeves, bushings, and one rear wheel (`rear_rim`, `rear_hub_washer`, `tire`, `rim_ring`). Test with the real 3 V 1218 N20 motor on the 3.2 V buck + paralleled DRV8833. **This is a go/no-go gate:** print nothing large before it passes.
3. **Print one front 6804 corner on `bench_fork`** to verify bearing race isolation, free wheel spin and steering stops.
4. Then print the front and rear modules, decks, wishbones and shocks, and only then the tub and shell.

`SPRING_T` changes both `shock_spring` and `shock_tube`: export and print them together. `SAVER_T` changes `saver_spring`, `rack` and `peg_carrier`.

**Measure before printing:** the 1218 N20 motor body/shaft/boss, SG90 overall height from case to spline tip (29–31 mm fits) and plastic horn (`HORN` in [`suspension.py`](rc_cad/suspension.py)), and the 4S battery holder + boards.

## Front 6804 free-wheel corner

![Front 6804 corner section](../docs/img/front_corner_section.png)

Each front wheel runs on a bought **6804Z / 6804ZZ** steel ball bearing (`20 x 32 x 7 mm`) over a solid, Z-symmetric PETG spindle (`front_upright`, one STL serves left and right). The bearing races are strictly isolated:

- **Stationary side:** `front_upright` (22.8 mm inboard shoulder) and `spindle_cap` (22.8 mm OD, 1x M3x12 center screw) clamp only the inner race, staying clear of the metal shields and outer race. The spindle journal stops 0.15 mm short of the bearing face so the cap always clamps steel, not plastic.
- **Rotating side:** `front_rim` (29.2 mm ID inboard lip) and `front_hub_cap` (3x M3x12 screws, outer-race retention spigot and 25.0 mm central clearance pocket) capture only the outer race, staying >= 1.05 mm clear of the stationary `spindle_cap` and its screw head.

**Assembly:** fit `c_hub` over `front_upright` from inboard and install both M3x12 kingpins **before** fitting the wheel (the kingpins cannot enter once the wheel is on, though the 3.6 mm radial key hole through rim and tire reaches both heads for tightening). Stretch `tire` onto `front_rim`, press in the orange `rim_ring`, seat the 6804Z bearing into `front_rim`, slide the wheel onto `front_upright`, bolt `spindle_cap` (1x M3x12), and bolt `front_hub_cap` (3x M3x12).

**Check:** the wheel must spin freely with zero drag once both caps are snug. If it binds, verify the 6804Z shield recess and tune `SEAT_CLEAR` using `coupon_bearing`.

## Rear 2-stage step-up gearbox

![Rear 2-stage step-up gearbox (open)](../docs/img/gearbox_open.png)

![Rear 2-stage step-up gearbox (cross-section)](../docs/img/gearbox_section.png)

- **Print settings:** print all three gears (`gear_stage1_drive`, `compound_laygear`, `gear_stage2_output`), both half-shafts (`rear_half_shaft_left`, `rear_half_shaft_right`), `rear_axle_sleeve`, `rear_bushing`, `rear_axle_clip` and `rear_hub_washer` at **100% infill** in PETG. Print `rear_axle_sleeve` and `rear_bushing` vertically at **0.12 mm layers** so the 12 mm journal runs smoothly. `compound_laygear` prints big-gear-down with zero overhangs; all gears include a 0.35 mm bottom chamfer for elephant's-foot relief.
- **Lubrication:** apply a light coat of silicone or PTFE grease to the gear teeth, the layshaft M3x30 shank, and the 12 mm rear axle bushings/sleeves.
- **Ratio swaps without teardown:** `rear_gearbox_cover` clears the left trailing-arm flange. Undo the 4x M3x12 cover screws and 1x M3x30 layshaft bolt, slide the cover `+8.5 mm` in `+Y` and lift straight up (`+Z`) between the rear module spars to swap gears without removing the wheels, trailing arms or tub.

**Shock assembly (all 4 corners):** pass `shock_rod` through `shock_spring`, push it into `shock_tube` at 90 degrees, close it by ~3 mm and turn. It turns only one way and locks once both eyes are bolted.
