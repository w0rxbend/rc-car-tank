# Plan

## Decisions

| Area | Choice | State |
|---|---|---|
| Drive | 2WD RWD live axle, 1x 1218 right-angle N20 (3 V, 30 RPM) + 2-stage printed PETG step-up gearbox (`32x16` 4.00:1 default; `30x18` / `34x14` swappable) | Modelled |
| Rear axle | Locked spool (no differential), two-piece 7 mm hex PETG half-shafts + 12 mm greased PETG sleeves/bushings + orange snap-in `rear_axle_clip` retention | Modelled |
| Front corners | Free-wheeling double wishbone on 2x 6804Z (20 x 32 x 7 mm) steel ball bearings | Modelled |
| Steering | Front SG90 servo with TPU servo saver in the rack | Modelled |
| Suspension | Front double wishbone (+14 / -7 mm) and rear trailing-arm live axle (+14 / -7.45 mm), shared TPU shocks on all 4 corners | Modelled |
| Wheels | 100 x 44 mm crawler tires (`88x40` fallback), 260 mm wheelbase, 210 mm track | Modelled |
| Battery | 4x 18650 Li-ion (NCR18650B), 4S (widened 94–99 mm inner battery bay) | Decided |
| MCU | ESP32-S3, 44-pin dev board | Decided |
| Motor driver | 1x DRV8833 (both H-bridges paralleled for the single 3 V N20 motor) | Decided |
| Power rails | Dedicated 3.2–3.3 V buck for DRV8833 + 3 V N20 motor; separate 5.0 V buck for ESP32-S3 + SG90 | Decided |
| Fasteners | 59 total, 100% M3 button-head (38x M3x12, 16x M3x20, 5x M3x30; zero M2, single 2.0 mm hex key) | Modelled |
| Printer | Bambu Lab A1 mini, 180 x 180 x 180 mm; all 54 STLs <= 170 mm including 5 mm brim | Verified in CAD |
| Radio | ESP-NOW (`car` and `controller` ESP-IDF apps) | Decided (not started) |
| Tools | CadQuery (`uv` + `pytest`), ESP-IDF (planned), C++ host test harness (planned) | Decided |

The full mechanical design, gearbox analysis, loads, mass breakdown and risks are in [`design/spec.md`](design/spec.md).

## Power

```
4S pack (12.4-16.8 V) - BMS - 5 A fuse - switch -+- 3.2-3.3 V buck - 1x DRV8833 (paralleled) - 1x 3 V N20 motor
                                                 +- 5.0 V buck     - ESP32-S3, SG90 servo
```

- **Never connect the 4S pack to DRV8833 VM:** the pack reaches 16.8 V full against the DRV8833's 10.8 V limit.
- **Never feed the 3.0 V N20 motor from 5 V or 6 V:** set the dedicated motor buck to **3.2 V** (`MOTOR_RAIL_V = 3.2`, max 3.3 V) and verify with a multimeter *before* wiring DRV8833 VM. The extra 0.2 V compensates DRV8833 MOSFET drop so the motor sees ~3.0 V under load.
- **Paralleled H-bridges:** tie DRV8833 `AIN1 + BIN1`, `AIN2 + BIN2`, `AOUT1 + BOUT1`, and `AOUT2 + BOUT2` together to halve driver resistance and double current headroom for motor stall peaks.
- **Bulk decoupling:** 1000 uF, 16 V low-ESR electrolytic capacitor across the 3.2 V rail close to DRV8833 VM/GND.
- **Battery sensing:** 100k / 22k voltage divider with 100 nF to GND on GPIO 10. Warn at 13.2 V, smooth ramp-stop at 12.4 V.
- **USB safety:** do not connect USB while the 5.0 V buck is powered until the ESP32-S3 board's backfeed protection is verified.

## Car GPIO pin map

With one paralleled DRV8833 driving a single rear motor, motor control uses only two LEDC PWM channels instead of eight:

| Function | GPIO | Notes |
|---|---|---|
| Rear drive motor (`AIN1+BIN1`, `AIN2+BIN2`) | 4, 5 | 20 kHz LEDC PWM, fast-decay coast mode |
| I2C SDA, SCL (optional IMU) | 8, 9 | Reserved |
| Battery voltage monitor (ADC1) | 10 | 100k / 22k divider + 100 nF to GND |
| Steering servo (MCPWM) | 11 | 50 Hz standard RC servo signal |
| DRV8833 `nSLEEP` / `STBY` | 12 | 10k pulldown to GND (keeps driver off at boot) |
| DRV8833 `nFAULT` (optional) | 13 | Open-drain input with internal pullup |

Avoid boot strapping pins (0, 3, 45, 46), native USB (19, 20), octal PSRAM (35–37) and onboard LED (48).

## Control and mandatory drivetrain protection

Because the 1218 brass worm reduction is **self-locking (non-backdrivable)**, abrupt braking or instantaneous direction reversal slams vehicle inertia directly into the printed PETG spur gears. Firmware (`firmware/README.md`) must enforce:

- **PWM mode:** 20 kHz, fast-decay / coast mode (`IN1=PWM, IN2=0`, idle `0, 0`; **never** short-brake `1, 1`).
- **Slew-rate limiter:** acceleration `<= 300 %/s` (~330 ms 0 -> 100%), deceleration `<= 250 %/s` (`>= 400 ms` 100% -> 0%).
- **Direction reversal dwell:** hold 0% duty for `>= 250 ms` across zero before reversing polarity.
- **Radio failsafe:** if no valid ESP-NOW packet arrives for `> 250 ms`, execute the same `>= 400 ms` smooth ramp-down to 0% (never instant stop).
- **No software differential needed:** the rear live axle uses a solid locked spool, so control reduces to smoothed throttle + front Ackermann steering.

## Milestones

The whole car is modelled and passes all CAD tests. Nothing has been printed, wired or bench-tested yet.

1. **Coupons:** print `coupon_screw`, `coupon_bearing`, `coupon_pivot`, `coupon_gear_mesh`, `coupon_spring`, `coupon_saver`. Set `M3_PILOT`, `SEAT_CLEAR`, `JOURNAL_CLEAR`, `M3_PIVOT`, `GEAR_BACKLASH`, `SPRING_T` and `SAVER_T` in `params.py`.
2. **Rear gearbox go/no-go bench pull test:** print and assemble the rear live-axle gearbox (`32x16` default), greased gears/bushings, real 3 V 1218 N20 motor on the 3.2 V buck + paralleled DRV8833, and one loaded rear wheel. **Must pass the [pull test](design/spec.md#16-test-prints-and-gono-go-bench-pull-test) (or switch to `30x18` / `88x40` and pass) before printing large chassis parts.**
3. **Front 6804 corner check:** print one front corner + `bench_fork`; verify bearing race isolation, zero-drag spin and steering stops.
4. **Bench electronics and firmware:** verify 3.2 V and 5.0 V bucks under load, measure motor no-load RPM and stall current, implement and host-test (`harness/`) the ESP-NOW packet, slew-rate limiter, reversal dwell and battery/radio failsafe.
5. **Front and rear axles:** print and assemble both modules, shock decks, wishbones, shocks, steering rack/servo, and complete rear live axle.
6. **Rolling chassis:** print tub and sleds, install battery, electronics, wiring and switch. Weigh the rolling car and verify real-world slope/floor pull to lock in the final `RC_GEAR` preset.
7. **Body:** print and fit the white `shell` and `servo_lid` nose.

## To measure (`MEASURE` checklist)

Check every item below against physical parts before committing to large prints:

- **1218 right-angle N20 motor (`JL-N20-3V-12Z-301-43-C`):** brass gearbox (`12.0 x 10.0 x 18.0 mm`), shaft inset (`4.5 mm`), boss (`5.0 mm OD x 1.5 mm`), D-shaft (`3.0 mm OD`, `2.5 mm` flat, `10.0 mm` length), N20 can (`15.0 mm`) + terminal allowance (`3.0 mm`), no-load RPM, stall torque and stall current at 3.0–3.2 V.
- **6804Z / 6804ZZ bearings (2x):** OD (`32.0 mm`), ID (`20.0 mm`), width (`7.0 mm`), inner-race OD (`>= 23.4 mm` so 22.8 mm shoulder/cap clear shields) and outer-race ID (`<= 28.6 mm` so 29.2 mm rim lip/spigot clear shields); confirm fit on `coupon_bearing`.
- **SG90 servo:** overall height from case to spline tip (`29–31 mm` fits), body (`23.0 x 12.2 x 22.7 mm`), ear span (`32.5 mm`) and thickness (`2.5 mm`), and supplied plastic horn dimensions (`HORN` in `cad/rc_cad/suspension.py`).
- **4S 18650 battery holder:** check series vs parallel cell wiring with a multimeter before touching the BMS, outer envelope (`<= 82 x 80 x 21 mm` fits), and tab location/length (`<= 4 mm` free per end unless `BATTERY_WIRE` is increased).
- **Electronics boards and hardware:** ESP32-S3 (`28 x 63 x 12 mm`; tight 0.2–0.5 mm length clearance), DRV8833 (`18 x 21 x 5 mm`), 4S BMS (`20 x 60 x 5 mm`), both buck converters (`22 x 44 x 15 mm`; pre-trim lower buck to 3.2 V), 1000 uF 16 V capacitor (`10 x 20 mm`), inline fuse holder (`8 x 28 x 8 mm`), and rocker switch cutout (`13 x 20 mm`).
- **Printer and filaments:** A1 mini PETG hole/bearing/gear clearances via the four PETG coupons, and real 95A TPU stiffness via `coupon_spring`, `coupon_saver`, and one test tire before printing four.
