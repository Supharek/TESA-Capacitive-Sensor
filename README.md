# Coffee Bean Moisture Sensor (LM393 + Parallel Copper Plates)

**TESA Top Gun Rally 2026 (Team TGR-31 · 5-member team) · ESP32, LM393 Comparator, Copper-Plate Sensor Box, Hardware Calibration**

For the TESA Top Gun Rally 2026 Track 1 challenge, our team built a capacitive coffee bean moisture sensor using an `ESP32`, an `LM393` comparator circuit, and a custom parallel copper-plate sensor box.

## My Role in Team TGR-31

- **Hardware & ESP32 Owner:** Responsible for the sensing circuit and ESP32 subsystem—building the `LM393` + `1 MΩ` RC charging circuit, **assembling the sensor box and soldering the electrical leads to parallel copper plates**, calibrating against reference coffee bean moisture samples, and testing the firmware iterations developed with AI-assisted coding.

## Calibration & Competition Measurement Results (`firmware/`)

- **3-Point Coffee Bean Calibration (`TGR31-V7.ino`):** Calibrated the custom sensor box against 3 reference moisture levels: **7.2%**, **11.2%**, and **14.5%**.
- **Real Competition Test Comparison:** Achieved **under 5% relative error** on live coffee bean moisture testing compared to the judges' standard moisture meter.

## Real-World Debugging: Solving Laptop Adapter Calibration Offset

On our practice workbench, the circuit matched reference readings closely—yet when plugged into the judge's computer, the reading shifted dramatically. Tracing the difference between setups revealed that calibration was affected while the laptop AC power adapter was connected. **Unplugging the charger and re-calibrating on laptop battery power** removed the offset and brought readings closely in line with the judges' standard meter.

## Coffee Moisture Calibration Curve (ESP32 + LM393 Board)

![TGR-31 Board V7 Coffee Moisture Calibration Graph](assets/TGR31_Graph_Board_V7.png)

[← Back to Profile](https://github.com/Supharek)
