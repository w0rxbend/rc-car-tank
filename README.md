# RC car (RWD live-axle buggy)

A 3D-printed RWD off-road buggy driven by a single 1218 right-angle N20 gearmotor (3 V, 30 RPM) through a 2-stage printed PETG step-up spur gearbox on a trailing-arm live rear axle, with 6804Z ball-bearing front corners, shared TPU shock absorbers, and front servo steering. Only the motor, two front bearings, servo, electronics, battery, wiring and M3 screws are bought.

**Status:** the whole car is modelled and checked in CAD (54 printable STLs fit the A1 mini, zero static or dynamic overlaps across 11 poses, assembly order and hex-key reach verified). Firmware and host tests are not started yet. **Nothing has been printed or bench-tested on hardware yet.**

![Car](docs/img/car_hero.png)

| | |
|---|---|
| Size | 370.0 x 256.0 x 120.2 mm; 260 mm wheelbase, 210 mm track, 100 x 44 mm crawler tires (88 x 40 mm fallback) |
| Drivetrain | RWD live axle; 1x 1218 right-angle N20 (3 V, 30 RPM) + 2-stage PETG step-up gearbox (`32x16` 4.00:1 default; `30x18` 2.78:1 torque / `34x14` 5.90:1 speed) |
| Front corners | Free-wheeling double wishbone on 2x 6804Z (20 x 32 x 7 mm) steel ball bearings |
| Suspension | Front double wishbone (+14 / -7 mm) and rear trailing-arm live axle (+14 / -7.45 mm), shared TPU shocks |
| Ground clearance | Chassis 27.6 mm at rest (13.6 mm at +14 mm bump); rear gearbox pod 37.0 mm at rest (34.25 mm at +14 mm bump) |
| Speed (no-load) | 0.63 m/s at 120 RPM on 100 mm tires (`32x16`); 0.44 m/s (`30x18`) to 0.93 m/s (`34x14`) |
| Mass | 1399 g estimate (973 g printed + 61 g screws + 365 g bought; under 1400 g limit, 1.25 kg target) |
| Printer | Bambu Lab A1 mini (180 x 180 x 180 mm); all 54 STLs fit <= 170 mm including 5 mm brim |
| Screws | 59 total, 100% M3 button-head (38x M3x12, 16x M3x20, 5x M3x30; zero M2, single 2.0 mm hex key) |

![Low front view](docs/img/car_low.png)

![Rear live-axle view](docs/img/car_rear.png)

![Rear 2-stage step-up gearbox (open)](docs/img/gearbox_open.png)

![Rear 2-stage step-up gearbox (cross-section)](docs/img/gearbox_section.png)

![Exploded view](docs/img/car_exploded.png)

| Folder | Contents |
|---|---|
| [`cad/`](cad/) | Parametric CadQuery models and geometry, clearance, gear-mesh and assembly tests |
| [`viewer/`](viewer/) | Interactive 3D viewer: run `uv run python -m rc_cad.web` in `cad/`, then open `viewer/index.html` |
| [`firmware/`](firmware/) | Planned ESP-IDF apps (`car` and `controller` over ESP-NOW) and mandatory worm-drivetrain protection rules |
| [`harness/`](harness/) | Planned host C++ unit tests and pre-chassis rear-gearbox bench pull test |
| [`docs/plan.md`](docs/plan.md) | Decisions, 3.2 V / 5.0 V power tree, GPIO pin map, milestones, `MEASURE` checklist |
| [`docs/design/spec.md`](docs/design/spec.md) | Mechanical design: gearbox & presets, front 6804 corner, suspension, loads, mass, assembly, risks |
