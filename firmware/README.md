# Firmware

Not started. Planned: ESP-IDF apps `car` and `controller` over ESP-NOW, driving:

- **1x 1218 right-angle N20 motor (3V, 30 RPM)** via **1x DRV8833** (both H-bridges paralleled) powered by a dedicated **3.2 V** buck converter (never 5 V or 6 V).
- **1x SG90 steering servo** powered by the **5.0 V** logic buck.
- **4S Li-ion voltage monitor** (100k / 22k divider on GPIO 10; warn at 13.2 V, smooth ramp-stop at 12.4 V).

## Mandatory drivetrain protection rules

Because the 1218 brass worm stage is self-locking (non-backdrivable), abrupt braking slams vehicle inertia into the printed PETG spur gears:

- **PWM frequency:** 20 kHz, fast-decay / coast mode (`IN1=PWM, IN2=0`; idle `0, 0`; never short-brake `1, 1`).
- **Slew-rate limiter:** acceleration `<= 300 %/s` (~330 ms), deceleration `<= 250 %/s` (`>= 400 ms` from 100% to 0%).
- **Direction reversal dwell:** hold 0% duty for `>= 250 ms` across zero before reversing polarity.
- **Radio failsafe:** lost ESP-NOW packet (`> 250 ms` timeout) triggers the same `>= 400 ms` smooth ramp-down to 0%.
