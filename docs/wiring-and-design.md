Based on everything we've designed together, your project has evolved beyond a simple adaptive traffic light controller. It is now an **Intelligent Real-Time Traffic Light Control, Emergency Vehicle Priority and Fault Monitoring System**.

---

# Final Hardware Connections

## 1. ESP32 (ZY-ESP32)

### KY-038 Sound Sensors (Emergency Detection)

| Device       | ESP32    |
| ------------ | -------- |
| KY-038 #1 AO | GPIO34   |
| KY-038 #1 DO | Not Used |
| KY-038 #2 AO | GPIO35   |
| KY-038 #2 DO | Not Used |
| VCC          | 3.3V     |
| GND          | GND      |

Purpose:

* Detect ambulance, police and fire engine sirens.
* Override normal traffic operation.

---

## 2. IR Vehicle Detection Sensors

| Sensor | ESP32  |
| ------ | ------ |
| IR1    | GPIO32 |
| IR2    | GPIO33 |
| IR3    | GPIO27 |
| IR4    | GPIO14 |
| VCC    | 3.3V   |
| GND    | GND    |

Purpose:

* Detect vehicle presence.
* Allocate green lights according to traffic demand.

---

## 3. Traffic Light Modules

### Road 1

| LED    | ESP32  |
| ------ | ------ |
| Red    | GPIO4  |
| Yellow | GPIO16 |
| Green  | GPIO17 |

---

### Road 2

| LED    | ESP32  |
| ------ | ------ |
| Red    | GPIO18 |
| Yellow | GPIO19 |
| Green  | GPIO21 |

---

### Road 3

| LED    | ESP32  |
| ------ | ------ |
| Red    | GPIO22 |
| Yellow | GPIO23 |
| Green  | GPIO13 |

---

### Road 4

| LED    | ESP32  |
| ------ | ------ |
| Red    | GPIO2  |
| Yellow | GPIO15 |
| Green  | GPIO5  |

---

## 4. SIM800L GSM Module

| SIM800L | ESP32                         |
| ------- | ----------------------------- |
| TXD     | GPIO12                        |
| RXD     | GPIO26                        |
| GND     | GND                           |
| VCC     | External 4.0–4.2V (2A supply) |

Purpose:

* Send SMS alerts.
* Notify power failures.
* Notify power restoration.
* Can be extended for maintenance notifications.

---

## 5. ZMPT101B AC Voltage Sensor

| ZMPT101B | ESP32  |
| -------- | ------ |
| OUT      | GPIO25 |
| VCC      | 3.3V   |
| GND      | GND    |

Purpose:

* Detect whether AC mains power is present.
* Detect electrical faults or power outages.
* Trigger GSM alerts when power is lost or restored.

---

# Overall System Architecture

```text
                    AC MAINS
                        │
                 ZMPT101B Sensor
                        │
                  GPIO25 (ADC)
                        │
                Power Monitoring
                        │
                        ▼
                 ┌────────────────┐
                 │     ESP32      │
                 │ Traffic Control│
                 └────────────────┘
        ▲            ▲           ▲
        │            │           │
        │            │           │
   4 IR Sensors   2 KY-038   SIM800L GSM
 Vehicle Density   Sirens       SMS
        │            │           │
        └────────────┼───────────┘
                     │
             Traffic Decision Engine
                     │
          ┌──────────┴──────────┐
          │                     │
      Road 1 & 3           Road 2 & 4
          │                     │
      Traffic Lights       Traffic Lights
```

---

# Functional Flow

## Normal Mode

The system continuously monitors the four infrared sensors.

* No vehicles → all roads remain red.
* One road has vehicles → that road receives green.
* Opposite roads (1 & 3 or 2 & 4) with vehicles → both receive green simultaneously because they do not conflict.
* Conflicting roads with vehicles → adaptive timed alternation.
* Vehicles on all roads → corridor-based alternation between Roads 1 & 3 and Roads 2 & 4.

---

## Emergency Vehicle Priority

The two KY-038 sound sensors monitor the two traffic corridors.

When an emergency siren is detected:

* Road 1 & Road 3 corridor receives immediate priority if the siren is detected on that corridor.
* Road 2 & Road 4 corridor receives immediate priority if the siren is detected there.
* All conflicting roads are switched safely to red using a yellow transition.
* The emergency corridor remains green until the emergency is cleared (e.g., by the Python siren recognition system or timeout).

---

## Fault Monitoring

The ZMPT101B continuously measures the presence of AC mains voltage.

If mains power fails:

* The traffic lights lose AC power.
* The ESP32 remains operational using a battery backup.
* The SIM800L sends an SMS such as:

> ALERT: Traffic Light Controller – Main Intersection. AC power failure detected. Traffic lights are offline. Dispatch maintenance immediately.

When mains power is restored:

> UPDATE: Traffic Light Controller – Main Intersection. AC power restored. Traffic lights are operational.

---

# Final Project Description

## 1.1 Background of the Study (Updated)

Traffic congestion is becoming an increasingly significant challenge in urban areas due to rapid urbanization, population growth and increased vehicle ownership. Efficient traffic management has therefore become essential for ensuring the safe and smooth movement of vehicles through road intersections.

Traffic lights play a vital role in regulating traffic flow by assigning the right-of-way to different traffic streams. However, many existing traffic signal systems, particularly in Zimbabwe, still operate using fixed-time control strategies that allocate equal green signal durations regardless of the actual traffic demand. Consequently, roads with few or no vehicles may receive unnecessary green signal time while heavily congested roads experience long waiting times, leading to increased congestion, delays and fuel consumption.

Another major limitation of conventional traffic light systems is the lack of real-time fault monitoring. Electrical failures, damaged wiring or power outages may cause traffic lights to stop functioning, yet these faults are often discovered only after they have significantly disrupted traffic flow. Such failures increase the likelihood of congestion, accidents and the need for manual intervention by traffic police.

Furthermore, emergency vehicles such as ambulances, police vehicles and fire engines frequently encounter delays at signalized intersections because traditional traffic lights cannot recognize or prioritize them. These delays can negatively affect emergency response times and public safety.

Recent advances in embedded systems, intelligent transportation systems (ITS), wireless communication and sensor technologies provide opportunities to develop adaptive traffic management solutions capable of responding dynamically to real-time road conditions while also supporting remote monitoring and emergency vehicle prioritization.

This project therefore proposes the design and development of an **Intelligent Real-Time Traffic Light Control, Emergency Vehicle Priority and Fault Monitoring System**. The proposed system integrates infrared vehicle detection sensors for adaptive traffic control, sound sensors for emergency vehicle priority, an ESP32 microcontroller for real-time decision-making, a SIM800L GSM module for remote fault notifications and a ZMPT101B voltage sensor for electrical fault detection. The system aims to improve traffic flow efficiency, reduce congestion, prioritize emergency vehicles and provide immediate alerts whenever traffic light power failures occur.

---

## Final Project Title

**Design and Development of an Intelligent Real-Time Traffic Light Control, Emergency Vehicle Priority and Fault Monitoring System Using ESP32**

This title accurately reflects all the major features of your prototype:

* Adaptive traffic control based on vehicle density.
* Emergency vehicle priority using siren detection.
* Automated fault detection using AC voltage monitoring.
* GSM-based remote alerting.
* Real-time operation using the ESP32.
