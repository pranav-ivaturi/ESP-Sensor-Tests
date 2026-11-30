# 1 MPa pressure sensor test

For a classic ESP32 and a 5 V analog sensor. The pressure conversion assumes 0.5–4.5 V corresponds to 0–1 MPa; confirm this against the exact sensor documentation before relying on pressure readings. Wire colours must also be confirmed for the actual sensor.

Connect the sensor's supply to 5 V and its ground to ESP32 ground. Connect its signal to GPIO 34 through a 10 kΩ resistor, and connect a second 10 kΩ resistor from GPIO 34 to ground. This divider halves the signal; do not connect a 5 V sensor output directly to the ESP32. Verify the GPIO voltage with a multimeter before connecting it.

Build and flash as an ESP-IDF ESP32 project and open the serial monitor. Output shows averaged raw ADC, estimated sensor voltage, and estimated pressure in pascals. The ESP32 ADC is calibrated in software, but sensor, resistor, and supply tolerances still affect accuracy. Check against a known pressure before using the measurement for decisions, especially in a braking system.

From an ESP-IDF-enabled PowerShell terminal in this project directory, run `idf.py build` and then `idf.py -p COMx flash monitor`, replacing `COMx` with the board's port.
