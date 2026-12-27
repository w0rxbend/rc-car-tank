# Test harness

Not started. Planned:

1. **Host unit tests** for the shared plain-C++ ESP-NOW packet format, slew-rate limiter, reversal dwell, and battery/radio failsafe logic.
2. **Pre-chassis rear-gearbox bench pull test (go/no-go gate):** assemble the rear live-axle gearbox (`32x16` default preset), greased PETG gears and 12 mm bushings/sleeves, real JL-N20-3V motor on the 3.2 V rail + DRV8833, and one 100x44 mm rear wheel loaded with 688 g (55% rear weight share). Measure strap-brake pull at 50-60% no-load speed (`>= 80 g` GO for `32x16`; `55-80 g` conditional GO / swap to `88x40` tires; `< 55 g` swap to `30x18` torque gears).

CAD geometry, clearance, and printability tests live in `cad/tests`.
