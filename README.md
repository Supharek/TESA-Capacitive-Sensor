# Precision Capacitive & Coffee Moisture Sensor

**TESA Top Gun Rally 2026 (Team TGR-31 · 5-member team) · ESP32, LM393P Comparator, C++, Hardware Calibration**

For the TESA Top Gun Rally 2026 Track 1 challenge, our team built a circuit and ESP32 measurement system to measure small reference capacitors (**5–20 pF**) accurately against the judges' standard meter and extend the method to estimate coffee bean moisture using parallel copper plates.

## My Role in Team TGR-31

- **Hardware & ESP32 Owner:** Responsible for the entire hardware sensing and ESP32 subsystem—building the `LM393P` + `1 MΩ` RC charging circuit, fabricating the parallel copper-plate sensor fixture, calibrating against reference capacitors using a multimeter and capacitance meter, and testing all firmware iterations (`V4`–`V7` and backup ADC) developed with AI-assisted coding.

## Measurement Method (`firmware/`)

- **Primary (`TGR31-V7.ino`):** Charges the unknown capacitor through a `1 MΩ` resistor and uses an `LM393P` comparator to detect the voltage threshold. The ESP32 reads the GPIO register directly (`REG_READ`) with 240 MHz CPU cycle timing (~4.17 ns resolution), applies trimmed-mean filtering, and stores calibration parameters in NVS.
- **Backup (`TGR31-Backup-ADC.ino`):** Fixed-time ADC sampling fallback (`GPIO 34`) prepared in advance in case the comparator hardware encountered issues during competition.

## Real-World Debugging Breakthrough: Laptop Adapter Ground Leakage

1. **Bench Noise Reduction:** Grounding the unused `LM393` comparator pins (pins 5–6) and adding a `0.1 µF` decoupling capacitor reduced measurement scatter (standard deviation) by **~4×**.
2. **Solving the Calibration Offset Bug:** On our practice workbench, the circuit matched reference values closely—yet when plugged into the judge's computer, the reading dropped to **0**. Investigating the difference between environments revealed **electrical leakage from the laptop's AC power adapter** coupling through USB ground into the high-impedance (`1 MΩ`) sensing node, corrupting our stored calibration baseline. Moving away from the leaky bench and **re-calibrating on laptop battery power (unplugged)** eliminated the ground leakage and brought readings closely in line with the judge's standard meter.

## Coffee Moisture Calibration Curve (ESP32 + LM393 Board)

![TGR-31 Board V7 Coffee Moisture Calibration Graph](assets/TGR31_Graph_Board_V7.png)

[← Back to Profile](https://github.com/Supharek)
