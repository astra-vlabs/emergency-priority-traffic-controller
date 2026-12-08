# Intelligent Traffic Light Control, Emergency Vehicle Priority & Fault Monitoring

ESP32 firmware for a four-road intersection prototype with three subsystems:

1. **Adaptive traffic control**: four IR vehicle sensors drive two signal corridors (Roads 1 & 3 and
   Roads 2 & 4). Green time grows with the number of roads demanding service and is bounded by
   minimum and maximum limits, with a mandatory amber and an all-red clearance phase.
2. **Emergency vehicle priority**: two KY-038 sound sensors (one per corridor) detect sirens and hold
   that corridor green. Emergency mode is released a few seconds after the siren stops and is capped by
   a failsafe timeout.
3. **Mains fault monitoring**: a ZMPT101B sensor measures AC mains by RMS. On a power failure, a
   restore, or a disconnected sensor, a SIM800L **calls the operator for 15 s, hangs up, then sends a
   detailed SMS** that includes the site name.

The whole system is a single Arduino sketch with no external libraries:
`traffic_controller/traffic_controller.ino`.

## Hardware

| Component | ESP32 pin(s) |
|---|---|
| KY-038 #1 AO (corridor A siren) | GPIO34 |
| KY-038 #2 AO (corridor B siren) | GPIO35 |
| IR1 – IR4 | GPIO32, 33, 27, 14 |
| Road 1 R / Y / G | GPIO4, 16, 17 |
| Road 2 R / Y / G | GPIO18, 19, 21 |
| Road 3 R / Y / G | GPIO22, 23, 12 |
| Road 4 R / Y / G | GPIO2, 15, 5 |
| SIM800L TXD → ESP32 RX | GPIO13 |
| SIM800L RXD ← ESP32 TX | GPIO26 |
| ZMPT101B OUT | GPIO25 |
| SIM800L VCC | **External 4.0–4.2 V, 2 A supply** (never the ESP32 3V3 rail) |

Full wiring and design notes: `docs/wiring-and-design.md`. The pin map in the sketch header is
authoritative where the two differ (SIM800L TXD and Road 3 green were swapped between GPIO12 and
GPIO13).

### Hardware cautions (from the sketch header)

- **GPIO12 must be LOW at boot.** A high level selects 1.8 V flash and the board boot-loops with
  `invalid header: 0xffffffff`. The SIM800L TXD idles high, which is why it was moved off GPIO12. This
  relies on a common-cathode (active-high) light module.
- GPIO2 and GPIO15 are also strapping pins. If flashing fails, unplug the Road 4 red/yellow LEDs.
- GPIO25 is on ADC2, which stops working while Wi-Fi is active. Do not add Wi-Fi without moving the
  mains sensor.
- The SIM800L browns out on transmit bursts if its supply is weak.

## Configuration

Edit the `USER CONFIGURATION` section at the top of the sketch:

| Setting | Purpose |
|---|---|
| `ALERT_PHONE` | Operator number in international format. **Set this to your own number before flashing.** |
| `SITE_NAME` | Location quoted in every SMS (keep it ≤ 36 characters so alerts fit in one SMS) |
| `CALL_RING_MS`, `POST_HANGUP_MS`, `SMS_RETRY_COUNT` | Alert behaviour |
| `T_GREEN_MIN`, `T_GREEN_PER_ROAD`, `T_GREEN_MAX`, `T_YELLOW`, `T_ALL_RED` | Signal timing |
| `T_EMERGENCY_HOLD`, `T_EMERGENCY_MAX` | Emergency hold and failsafe cap |
| `IR_ACTIVE_LOW`, `LED_ACTIVE_HIGH` | Sensor and lamp polarity |
| `MAINS_RMS_THRESHOLD`, `SIREN_MARGIN` | Detection thresholds (tune on first run) |

## Building and flashing

Use Arduino IDE 2.x with the **ESP32 Arduino core** and select an ESP32 Dev Module. From the command
line:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 traffic_controller
arduino-cli upload  --fqbn esp32:esp32:esp32 -p <PORT> traffic_controller
```

## Operation and serial console

Open the serial monitor at **115200 baud**. Every AT command and modem reply is echoed with
`[GSM TX]` / `[GSM RX]` tags.

| Key | Action |
|---|---|
| `?` | Command list |
| `S` | Status snapshot |
| `V` | Toggle live sensor streaming (for tuning) |
| `T` | Test the full alert path now (15 s call + SMS) |
| `R` / `F` / `D` | Simulate mains present / AC failure / sensor disconnected |
| `N` | Clear the simulation and use the real ZMPT101B |
| `G` | Re-run SIM800L initialisation and diagnostics |
| `A <cmd>` | Pass a raw AT command, e.g. `A AT+CSQ` |
| `C` | Recalibrate the sound sensors |
| `1` / `2` / `0` | Force emergency on corridor A / corridor B / clear |

The `1`/`2`/`0` commands also let an external siren recogniser (for example a PC-side audio classifier)
force emergency priority over USB serial. That program is not part of this project.

### First-run tuning

1. Press `V` to stream live mains and siren readings.
2. With mains connected, turn the ZMPT101B's multi-turn trimmer until the RMS value is well above
   `MAINS_RMS_THRESHOLD` (aim for 150+).
3. Set `SIREN_MARGIN` from the ambient levels printed at boot.
4. Press `T` to confirm the call and SMS path.
