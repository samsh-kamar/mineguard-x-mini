# MINEGUARD X Mini

A low-cost, Wi-Fi controlled rover for preliminary inspection of a model mine tunnel, built by team **The Sentinels**, BIT Sindri.

![Rover](images/02-rover-front.jpg)

> **Safety notice:** this is an educational prototype. It is not a certified mine-safety or rescue device (not DGMS certified), and its readings cannot show that a place is safe to enter.

## Poster
[![Poster](images/07-poster.png)](poster/MINEGUARD-X-Mini-poster.pdf)

## Problem
After blasting, a suspected gas leak or another underground incident, someone has to take the first look. This prototype explores doing that remotely with inexpensive parts.

## Features
- Phone or laptop dashboard served by the ESP32 itself; no internet needed
- Live video from an ESP32-CAM, with camera pan, auto scan and light control
- Front, left and right ultrasonic sensing; forward drive is blocked when an obstacle is close
- MQ-5 gas response shown relative to a clean-air baseline (not ppm), with Normal, Caution and Danger levels
- Buzzer alerts for high or rising gas response and for lost connection
- Inspection zone records with CSV export
- Rover stops if drive commands stop arriving

## Dashboard
![Dashboard](images/06-dashboard.jpg)

*Screenshot from a different build than the code in this repository.*

## Hardware
ESP32, ESP32-CAM, 2 x BTS7960 motor drivers, 4-motor chassis, 3 x HC-SR04, MQ-5, SG90 pan servo, buzzer, 2S 7.4 V battery.

## Architecture
The rover ESP32 runs a Wi-Fi access point and the dashboard (`http://192.168.4.1`). The ESP32-CAM joins it at `192.168.4.50` and streams video.

## Code
- [`code/rover_controller`](code/rover_controller/rover_controller.ino): ESP32 rover and dashboard (v3)
- [`code/camera_node`](code/camera_node/camera_node.ino): ESP32-CAM (v7)

Before uploading, replace `CHANGE_ME_123` with the same Wi-Fi password (8 characters or more) in both sketches, and `CHANGE_ME` with your own commander PIN in the camera sketch.

## Known limitations
- Anyone on the rover's Wi-Fi can drive it
- The rover dashboard sends no device ID or PIN to the camera, so the camera's control lock does not separate users
- If the front sensor gets no echo, forward drive is not blocked
- Side sensors warn but do not block movement
- The MQ-5 also responds to other gases such as LPG, uses a short demo warm-up and is not calibrated
- Control traffic is plain HTTP inside a WPA2 network
- The wiring is breadboard and jumper based, suited to demonstration only

## Future work
Certified multi-gas and oxygen sensing, thermal imaging, better underground communication, localisation and autonomous navigation.

## Team
Samsh Kamar, Tanvi, Mohammed Ishan Taha, Aman Kumar

## Competition
Accepted for and presented at the Model Presentation and Competition, Industry-Academia Conclave 2026, NIT Jamshedpur, 12 December 2026.

| | |
|---|---|
| ![Tunnel](images/03-rover-in-tunnel.jpg) | ![Side](images/05-rover-side.jpg) |
| ![Booth](images/04-team-at-booth.jpg) | ![Certificates](images/01-team-certificates.jpg) |

## Acceptance mail
![Acceptance mail](images/08-acceptance-mail.png)
