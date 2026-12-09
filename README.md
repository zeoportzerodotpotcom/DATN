# FarmSync - Environmental Monitor and Garden Controller

FarmSync is ESP32-C3 firmware for environmental monitoring, irrigation, and lighting control. It reads sensors, displays status on an OLED, stores configuration in ESP32 NVS, controls relays automatically or manually, and synchronizes data with Blynk.

Vietnamese documentation: [README.vi.md](README.vi.md)

## Features

- Temperature and humidity monitoring with AHT20.
- Ambient light measurement with BH1750.
- Pressure and altitude measurement with BMP280.
- Rain detection through analog and digital rain sensor outputs.
- Soil moisture measurement through an ADC with two-point calibration.
- Six OLED information pages on a 128×64 SSD1306 display.
- Pump and light relay control.
- Three operating modes:
  - **Sensor automation**: light by lux and pump by soil moisture.
  - **Schedule automation**: light and pump according to configured times.
  - **Manual**: direct control from the OLED or Blynk.
- On-device configuration for schedules, thresholds, and operating mode.
- Persistent schedules, thresholds, and the last automatic mode in NVS/Preferences.
- Safe startup in manual mode with both outputs off.
- ADC noise filtering using median sampling and EMA filtering.
- Relay debounce with repeated confirmations and minimum dwell time.
- Support for up to three Wi-Fi networks, automatic failover, and a provisioning portal.
- DS3231 and NTP time synchronization with UTC+7 as the default local zone.
- Remote monitoring and control through Blynk.
- Blynk.Air OTA with OLED progress.
- Serial diagnostics at 115200 baud.
- Task watchdog, relay GPIO readback checks, and a 12-hour automatic restart.

## Hardware

### Controller

- ESP32-C3 SuperMini or compatible ESP32-C3 board.
- Arduino-ESP32 Core 2.x or 3.x.
- USB CDC is used for Serial because GPIO20 is assigned to the NEXT button.

### Components

| Component | Purpose |
|---|---|
| SSD1306 128×64 | OLED display, I2C address `0x3C` |
| AHT20 | Air temperature and humidity |
| BH1750 | Ambient light |
| BMP280 | Pressure and altitude |
| DS3231 | RTC clock retention |
| Rain sensor | Analog and digital rain outputs |
| Soil moisture sensor | Analog output |
| 2 relay modules | Light and pump control |
| 3 push buttons | SELECT, PREV, NEXT |

### Pin map

| Function | GPIO |
|---|---:|
| I2C SDA | 1 |
| I2C SCL | 0 |
| Rain analog | 3 |
| Rain digital | 4 |
| Soil analog | 2 |
| Pump relay | 5 |
| Light relay | 6 |
| SELECT | 10 |
| PREV | 7 |
| NEXT | 20 |

Buttons use `INPUT_PULLUP`; pressing a button produces LOW.

Relays are **active-low** by default. For active-high relay boards, change:

```cpp
static constexpr bool RELAY_ACTIVE_LOW = false;
```

> Warning: relays and pumps can use high-voltage or high-current circuits. Use an appropriate supply, share ground safely, and never power a relay or pump directly from a GPIO pin.

## Required libraries

Install the following libraries in Arduino IDE:

- `Blynk` — BlynkSimpleEsp32_SSL
- `WiFiManager`
- `Adafruit GFX Library`
- `Adafruit SSD1306`
- `Adafruit AHTX0`
- `Adafruit BMP280 Library`
- `BH1750`
- `RTClib`

The firmware also uses ESP32 built-in libraries including `WiFi`, `Preferences`, `HTTPClient`, `Update`, and `ESP Task WDT`.

## Installation

1. Install Arduino IDE and add the Espressif ESP32 board package.
2. Install `ESP32 by Espressif Systems`.
3. Install all libraries listed above.
4. Open `DATN.ino`.
5. Select a compatible ESP32-C3 board, for example **ESP32C3 Dev Module**.
6. Enable USB CDC On Boot if required for USB Serial.
7. Select the correct COM/USB port.
8. Upload the firmware.
9. Open Serial Monitor at 115200 baud.

## Wi-Fi configuration

### Option 1: Provisioning portal

1. When no configured network is available, the ESP32 starts an AP:
   - SSID: `SmartMonitor-Setup`
   - Password: none
2. Connect a phone or computer to this AP.
3. Open `192.168.4.1` in a browser.
4. Select the Wi-Fi network and enter its password.
5. After a successful connection, credentials are saved in NVS.

The portal remains available if the device cannot connect to Wi-Fi for 30 seconds.

### Option 2: Compile up to three networks

Edit the constants at the top of `DATN.ino`:

```cpp
#define FARMSYNC_WIFI_SSID_1 "WiFi1"
#define FARMSYNC_WIFI_PASSWORD_1 "Password1"
#define FARMSYNC_WIFI_SSID_2 "WiFi2"
#define FARMSYNC_WIFI_PASSWORD_2 "Password2"
#define FARMSYNC_WIFI_SSID_3 "WiFi3"
#define FARMSYNC_WIFI_PASSWORD_3 "Password3"
```

Leave unused entries empty. The firmware tries networks in order and rotates to the next network when an attempt fails.

## Blynk configuration

1. Create a device/template in Blynk IoT.
2. Copy its Auth Token.
3. Add the values at the top of `DATN.ino`:

```cpp
#define BLYNK_TEMPLATE_ID "TMPL..."
#define BLYNK_TEMPLATE_NAME "FarmSync"
#define BLYNK_AUTH_TOKEN "..."
```

`BLYNK_TEMPLATE_ID` and `BLYNK_TEMPLATE_NAME` identify the template; runtime connection uses `BLYNK_AUTH_TOKEN`. If the token is empty, the firmware remains functional offline and does not attempt a Blynk connection.

### Virtual Pin map

| Pin | Type | Function |
|---|---|---|
| V0 | Output | Temperature, °C |
| V1 | Output | Air humidity, % |
| V2 | Input/Output | Fast/slow update mode |
| V3 | Output | Altitude, m |
| V4 | Output | Pressure, hPa |
| V5 | Output | Rain ADC value |
| V6 | Output | Rain status |
| V7 | Output | Light level, lux |
| V8 | Output | ESP32 chip temperature, °C |
| V9 | Input/Output | OLED enable |
| V10 | Input | Advance OLED page |
| V11 | Input/Output | Enable automatic mode |
| V12 | Input/Output | Enable manual mode |
| V13 | Input/Output | Manual light control |
| V14 | Output | Soil moisture, % |
| V15 | Output | Soil ADC value |
| V16 | Output | Pump state |
| V17 | Output | Light state |
| V18 | Output | Current mode: `0` sensor auto, `1` schedule auto, `2` manual |
| V19 | Input | NEXT button |
| V20 | Input/Output | Manual pump control |
| V21 | Input | SELECT button |
| V22 | Input | PREVIOUS button |
| V23 | Output | Local time `HH:MM` |
| V100 | Input | Confirm reset and 300-second deep sleep |
| Internal OTA | Input | Firmware URL from Blynk.Air |

Operating the light or pump through Blynk automatically switches the controller to manual mode. V19, V21, and V22 are momentary commands; firmware resets them to `0` after processing.

## Sensor calibration

### Soil moisture

Firmware converts ADC readings with:

```cpp
static constexpr uint16_t SOIL_ADC_DRY = 3000;
static constexpr uint16_t SOIL_ADC_WET = 1500;
```

Measure the ADC with the probe completely dry and in water or a wet medium according to the probe manufacturer's instructions, then replace these values. ADC values outside 50–4045 are considered invalid and cannot operate the pump.

### Default thresholds

| Parameter | Default |
|---|---:|
| Light ON when lux <= | 100 lx |
| Light OFF when lux >= | 150 lx |
| Pump ON when soil <= | 30% |
| Pump OFF when soil >= | 45% |

Light thresholds must differ by at least 10 lx; soil thresholds must increase in order.

## OLED and physical buttons

### Navigation

- **PREV**: previous page or menu item.
- **NEXT**: next page or menu item.
- **SELECT**: enter a menu or confirm a selection.
- **Hold SELECT for 1.2 seconds**: show the device IP for 15 seconds.
- After 10 seconds without interaction, the display returns to the dashboard.
- Pressing any button wakes the OLED if it is off.

### OLED pages

1. Dashboard: clock, date, mode, and relay states.
2. Air: temperature and humidity.
3. Environment: lux, pressure, and altitude.
4. Rain/soil: rain status, rain ADC, soil moisture, and soil ADC.
5. Network: Wi-Fi, SSID, IP, RSSI, and Blynk.
6. System: firmware, chip temperature, RTC, and uptime.

### Settings menu

Press **SELECT** on the main screen to open the menu:

1. Select mode.
2. Light ON time.
3. Light OFF time.
4. Pump ON time.
5. Pump OFF time.
6. Local manual control.
7. View sensors.
8. Light ON lux threshold.
9. Light OFF lux threshold.
10. Pump ON soil threshold.
11. Pump OFF soil threshold.
12. Exit menu.

To set a schedule, choose an item, adjust hours with PREV/NEXT, press SELECT for minutes, then press SELECT again to save.

### Local manual control

Select **DIEU KHIEN TAY** in the menu:

- PREV/NEXT selects Light, Pump, or Exit.
- SELECT toggles the selected item.
- This action uses the OLED only and automatically switches the system to manual mode.

### Mode selection at startup

Hold **PREV + NEXT** for approximately 0.7–1.2 seconds during power-up. The mode selection screen appears. Choose with PREV/NEXT and save with SELECT.

## Operating modes

### Sensor automation

- Light turns ON when lux is lower than or equal to the ON threshold.
- Light turns OFF when lux is greater than or equal to the OFF threshold.
- Pump turns ON when soil moisture is lower than or equal to the ON threshold.
- Pump turns OFF when soil moisture is greater than or equal to the OFF threshold.
- Every request must remain stable for 8 samples and at least 7 seconds.
- Minimum time between relay state changes is 15 seconds.
- During the first 5 minutes after startup, all automatic outputs remain OFF while sensors stabilize.

### Schedule automation

- Schedules use local UTC+7 time.
- When ON and OFF times are identical, that schedule is disabled.
- If ON time is later than OFF time, the schedule spans midnight.
- If valid RTC/NTP time is unavailable, automatic relays turn OFF safely.

### Manual mode

- Relays change only through OLED or Blynk commands.
- Switching between manual and automatic mode turns both relays OFF before applying the new mode.
- Every reboot starts in manual mode with both relays OFF.

## Time and RTC synchronization

- DS3231 initializes the clock before NTP is available.
- The firmware stores DS3231 time as UTC+7 and converts it to UTC for the ESP32 system clock.
- NTP updates the RTC after synchronization.
- A synchronized RTC is checked every 6 hours.
- If the RTC lost power or is invalid, firmware waits for NTP before using TLS/Blynk.

## Blynk.Air OTA

1. Upload the new firmware to Blynk.Air and obtain its URL.
2. Send the URL through Blynk's Internal OTA pin.
3. The device downloads, validates MD5 when provided, flashes, and reboots.
4. OLED displays update progress.

If download or flash fails, the current firmware remains active and normal operation continues. OTA runs only when Wi-Fi is connected.

## Manual deep sleep

Send `1` to V100 to request reset and 300-second deep sleep. Firmware saves the request in NVS, restarts, and displays a waiting message. On wake-up, the normal startup sequence resumes.

## Diagnostics

Open Serial Monitor at 115200 baud to inspect:

- Every sensor status.
- RSSI, IP, Wi-Fi, and Blynk status.
- Time, RTC, and NTP state.
- Relay state and actual GPIO level.
- Free heap and minimum free heap.
- Sensor warnings and relay mismatches.
- Mode changes and control commands.

The firmware emits a full snapshot every second.

## Troubleshooting

### Wi-Fi does not connect

- Check the SSID and password.
- Wait 30 seconds for the `SmartMonitor-Setup` portal.
- Connect to the portal and configure it again.
- Check Serial output for each connection attempt.

### OLED is blank

- Check 3.3 V power and SDA/SCL wiring.
- Confirm the OLED uses address `0x3C`.
- Check GPIO1/GPIO0.
- Press a button to wake the display.

### Sensors are missing

- Check I2C addresses in the startup scan log.
- AHT20: `0x38`.
- BH1750: `0x23`.
- BMP280: `0x76` or `0x77`.
- DS3231: `0x68`.
- Check common ground and I2C pull-up resistors.

### Relay does not operate

- Confirm whether the relay is active-low or change `RELAY_ACTIVE_LOW`.
- Check GPIO5 and GPIO6.
- Check relay power and trigger level.
- Watch for `[GPIO-FAULT]` logs.
- Remember that startup forces manual mode and automatic mode keeps outputs OFF for the first 5 minutes.

### Blynk does not connect

- Check the Auth Token.
- Check time: TLS requires a valid RTC or NTP.
- Confirm access to `blynk.cloud:443`.
- Check `Blynk reconnect failed` in Serial Monitor.

### Soil moisture reading is incorrect

- Recalibrate `SOIL_ADC_DRY` and `SOIL_ADC_WET`.
- Check the probe, supply, and ADC GPIO2.
- Never exceed 3.3 V on the sensor signal.

## Safety notes

- Do not power relays, pumps, or high-power loads directly from GPIO pins.
- Separate load and logic supplies where appropriate.
- Verify polarity and current rating before wiring.
- Test relays in manual mode before enabling automation.
- Do not share Auth Tokens or Wi-Fi passwords.
- Back up configuration before flashing a new firmware.

## Repository structure

```text
DATN/
├── DATN.ino       # ESP32-C3 firmware
├── README.md      # English documentation
└── README.vi.md   # Vietnamese documentation
```
