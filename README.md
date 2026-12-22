# Coffee moisture sensor

**TESA Top Gun Rally 2026 · Team TGR-31 · ESP32, LM393P, C++**

Our team needed a stable way to measure very small changes in capacitance. My work covered the measurement circuit, firmware timing and calibration.

## Measuring the charging time

I used an LM393P comparator to detect when the capacitor reached a threshold. The ESP32 read the GPIO register directly and counted CPU cycles at 240 MHz. I used a trimmed mean to reduce the effect of outliers and stored calibration values in nonvolatile memory.

## Reducing jitter on the bench

Repeated measurements of the same reference capacitor varied. We grounded the unused comparator inputs and added a 0.1 µF decoupling capacitor. The standard deviation fell by about a factor of four.

| Bench measurement | Result |
| --- | ---: |
| Reference capacitor range | 5–20 pF |
| Standard deviation across repeated measurements | 0.027–0.089 pF |
| Coefficient of variation | 0.17–0.42% |

These results describe the repeatability of the capacitance meter. Measuring moisture in coffee beans introduced a separate challenge.

## Moving to the sensor plates

With two 5 × 10 cm copper plates, I traced a roughly 1.8–2.0 pF disturbance to 50 Hz interference coupled through the power adapter. I also prepared a backup measurement method that sampled the voltage with the ESP32 ADC after a fixed 30 µs interval.

[← All projects](https://github.com/Supharek#selected-projects)
