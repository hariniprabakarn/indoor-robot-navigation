# RSSI-Based Indoor Robot Localization and Navigation

A physically implemented and tested ESP32-based 2WD robot for indoor localization, manual control and autonomous navigation using three ESP-NOW beacons, MQTT and a live Node-RED dashboard. An optional offline simulator allows exploration without hardware.

**How it works:** ESP-NOW RSSI → ESP32 robot → MQTT (Mosquitto) → Node-RED → position estimate, dashboard and motor commands. Localization uses median filtering, a calibrated log-distance path-loss model, weighted nonlinear least squares and fingerprint correction. Calibration contains 3,000 readings from 10 positions.

## Prototype and dashboard

<img src="assets/robot-prototype.png" alt="Physical ESP32 robot prototype" width="460">

<img src="assets/arena-dashboard.png" alt="Node-RED dashboard showing beacon positions, estimated robot position, target and motor controls" width="650">

## Repository

| Path | Purpose |
|---|---|
| `ESP32_Robot_Navigation/` | Arduino firmware, RSSI receiver and motor control |
| `Calibration/` | Raw readings, fingerprint summaries and model parameters |
| `Node_RED/` | Localization, navigation, dashboard and MQTT flow |
| `MQTT_Broker/` | Local Mosquitto configuration |
| `Offline_Demo/` | Python RSSI simulator |
| [Project report](iotprojectreport.pdf) | Calibration graphs, trilateration example, observations and prototype |

## Run the offline demo (no hardware)

Install Python 3, Node.js, Node-RED and Eclipse Mosquitto (including `mosquitto_pub`). From the repository root, open separate terminals:

```bash
mosquitto -c MQTT_Broker/mosquitto_demo.conf
node-red
```

Open http://localhost:1880, choose Menu → Import, select `Node_RED/NodeRED_Robot_MQTT_Flow.json`, and Deploy. No extra Node-RED palette packages are required.

```bash
python3 Offline_Demo/simulate_rssi_mqtt.py
```

Open http://localhost:1880/robot. Wait for several RSSI samples to see the estimated position. The robot remains offline and AUTO is disabled by design. Stop the simulator with Ctrl+C.

## Run with physical hardware

1. Use a classic ESP32 Dev Module, three ESP32 ESP-NOW transmitters, a 2WD chassis and compatible motor driver. Install Arduino IDE, Arduino-ESP32 core 3.x and PubSubClient.
2. Configure the three transmitters to send ESP-NOW packets to the robot on channel 1. The receiver uses sender MAC and radio RSSI, not packet contents. Transmitter firmware is not included in this repository.
3. Open `ESP32_Robot_Navigation.ino`. Set `AP_SSID`, `AP_PASS` (at least 8 characters) and replace the three example `beaconMacs` with your actual transmitter MACs in B1/B2/B3 order. Motor pins: IN1=26, IN2=27, IN3=14, IN4=32, ENA=25, ENB=33. Verify wiring and power before flashing. Serial monitor: 115200 baud.
4. Place beacons at B1=(9,0), B2=(0,0), B3=(2,11), in metres. For a different arena, recalibrate and update the embedded `cal` object and arena bounds in the Node-RED flow; editing the calibration JSON alone does not update the flow.
5. Flash the robot, connect the laptop to its Wi-Fi access point (default `ESP32_ROBOT`), and set laptop Wi-Fi IPv4 to `192.168.4.10`, subnet `255.255.255.0`. Robot IP: `192.168.4.1`. Start Mosquitto and Node-RED as above; stop the offline simulator first.
6. Open `/robot` on the local Node-RED server. Verify robot online and fresh beacon readings. Test manual controls with wheels lifted first. Set target, actual heading and calibrated turn rate before starting AUTO. Use EMERGENCY STOP if needed.

MQTT port: 1883. Topics: `robot/telemetry`, `robot/cmd`, `robot/availability`. The broker allows anonymous access for isolated local experiments only; never expose it to the internet. Motion commands must not be retained. Firmware includes boot-token checks, disconnect handling and a 1.2-second motion limit.

## Results and limitations

The physical robot was built and tested, including RSSI acquisition, calibration, localization, dashboard visualization and autonomous navigation. The system displayed the estimated robot position, beacon locations, target and distance to target. Autonomous navigation was implemented and tested, but reliable target-reaching was limited by heading/orientation estimation. The calibration covers only two lines in the arena, not a full 2D grid. The report illustrates algebraic trilateration; the supplied flow uses the weighted RSSI model and fingerprint correction, with its own stored calibration coefficients. These original implementations and numerical values are retained.

### RSSI calibration

![Measured RSSI and regression fits for all three beacons](assets/rssi-calibration.png)

Public-copy note: Wi-Fi credentials and beacon MACs are examples; original measurement values are unchanged.

- Harini Prabakaran & Mahalakshmi B
