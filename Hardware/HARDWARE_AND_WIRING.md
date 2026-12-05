# Hardware and Wiring

## Modules and connections
| Module | Role | Connection recorded in the firmware/handover |
|---|---|---|
| ESP32-C3 Super Mini | Controller, Wi-Fi, ADC and GPIO | Board-specific pin exposure must be checked |
| AD8232 ECG module | Analog ECG front end | OUTPUT GPIO3; LO+ GPIO6; LO- GPIO7; SDN to 3V3; power 3V3 and GND |
| MPU6050 / GY-521 | Accelerometer for motion and orientation | SDA GPIO4; SCL GPIO5; AD0 GND (address 0x68); power 3V3 and GND |
| TTP223 touch module | Touch input | I/O GPIO1; power 3V3 and GND |
| WS2812 / NeoPixel blue pixel | Active status indicator | DIN through 330 ohm resistor to GPIO10; 5 V and GND |
| 3.7 V Li-ion cell + 5 V powerbank boost module | Primary battery & 5 V rail | Boost 5 V out -> ESP32 5 V pin and GND |
| Battery voltage divider (optional) | Cell voltage & percentage sense | `BAT+ -> 10k -> GPIO0 (ADC1_CH0) -> 4.7k -> GND` |
| Charging detect (optional) | Charging vs. on-battery state | Charger 5 V/STAT -> GPIO20 (`CHARGE_ACTIVE_HIGH` in firmware) |
| INA219 sensor (optional) | Measured rail/cell voltage, mA, W | I2C `SDA GPIO4; SCL GPIO5` (address `0x40`) |
| Three Ag/AgCl electrode pads and cable | ECG signal pickup | Connect to the AD8232 electrode cable |

These assignments come from the sketch and handover. Confirm exact board and breakout revisions before wiring; variants can differ.

## Power
The prototype is powered from a 3.7 V Li-ion/LiPo cell through a 5 V powerbank boost/charger module connected to the ESP32-C3 5 V rail.

- **Optional battery percentage sensing:** Wiring a `10k / 4.7k` resistor divider from `BAT+` to `GPIO0` (`ADC1_CH0`) lets the firmware measure cell voltage (`~0.96 V` to `1.34 V` at the pin for `3.0 V` to `4.2 V`) and map it to percentage using a Li-ion discharge curve. At boot, `powerInit()` probes `GPIO0`; if no divider is wired, the dashboard shows `5V RAIL` instead of fake percentages.
- **Optional charging detection:** Wiring a charger status or divided 5 V USB-input signal to `GPIO20` (`U0RXD`, free when USB CDC On Boot is enabled) switches the status between `ON BATTERY` and `CHARGING`. Use `CHARGE_ACTIVE_HIGH = true` for a HIGH signal when charging, or `false` for an active-LOW open-drain `CHRG` pin. Do not apply an undivided 5 V signal directly to any ESP32-C3 GPIO.
- **Optional current/power measurement:** Connecting an INA219 (`0x40`) to the shared I2C bus (`GPIO4` SDA, `GPIO5` SCL) provides measured bus voltage, current (`mA`), and power (`W`) labeled `INA` on the dashboard. When no INA219 is detected, the firmware displays a real-time subsystem power estimate labeled `EST`.

The power-bank load, runtime, and charging bench tests remain pending.

Check the exact WS2812 input-level and current requirements. Do not assume a 3.3 V GPIO meets the data-input threshold when the LED is powered at 5 V.

## Bring-up status
The handover marks power/sensor bring-up as done. The detailed test matrix is in TEST_STATUS.md. Record board and module revisions, wiring, supply, firmware revision, and observations for reproducibility.

## Safety
- Educational prototype only; not for diagnosis, treatment, emergency response, or health decisions.
- The AD8232 breakout is not medical isolation. Do not attach electrodes to a person while the prototype is connected to a computer, charger, mains-powered equipment, or other unisolated equipment.
- Human testing requires a properly isolated, battery-only setup and qualified guidance.
- Verify supply voltage, GPIO limits, and module current requirements.
- Li-ion/LiPo cells can fail or burn if shorted, damaged, overcharged, or charged incorrectly. Use compatible protection and charging. Stop using damaged, swollen, hot, or leaking cells.
- Do not wear the prototype if conductors are exposed, the enclosure is uncomfortable, or any part heats unexpectedly.