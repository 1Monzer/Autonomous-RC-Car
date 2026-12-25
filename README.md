# MM-01 Autonomous RC Car

Completed in October 2025 · Uploaded to GitHub in December 2026

![The MM-01 four-wheel-drive car alongside its custom handheld remote](Media/Photos/1-Car+Remote.png)

[Build instructions](Instructions.md) · [Components](Hardware/Components_List.md) · [Code](Code/) · [Hardware](Hardware/) · [3D printing](3D%20Printing/) · [Photos](Media/Photos/) · [Request the video](Media/Videos/README.md) · [License](LICENSE.md)

## Overview

The MM-01 is a custom-built autonomous RC car powered by three Arduino Nanos, featuring manual joystick control, motion-based tilt steering, and autonomous obstacle avoidance. The project combines custom-designed PCBs, wireless communication, five ultrasonic sensors, and a 3D-printed remote controller equipped with a live telemetry display.

[**Request the full project video**](Media/Videos/README.md) for an edited showcase of the car and the custom remote working together.

## Key Features

- **Three driving modes.** Switch between joystick control, tilt steering and Autodrive from the remote.
- **Obstacle avoidance.** Three front sensors detect obstacles ahead. Two side sensors help the car choose which way to turn.
- **Four-wheel drive.** Two motor drivers control four DC motors. A knob on the remote adjusts motor power in all three modes.
- **Two-way communication.** Driving commands travel on one radio channel and the car sends sensor readings back on another.
- **Live dashboard.** The remote shows wheel RPM, speed (KMH & RPM), motor power, battery estimates, and more for both devices.
- **Custom hardware.** I designed a PCB for each device and a 3D-printed enclosure for the remote.

## Technical Specifications

| Specification          | Details                                            |
| ---------------------- | -------------------------------------------------- |
| Maximum speed          | **13.5 km/h at 1,100 RPM**                         |
| Drive                  | 4 DC motors, 2 DRV8833 motor drivers               |
| Microcontrollers       | 3 Arduino Nanos (ATmega328P)                       |
| Wireless link          | 3 NRF24L01 radio modules                           |
| Obstacle detection     | 5 HC-SR04 ultrasonic sensors                       |
| Wheel speed            | 2 LM393 optical sensors with 20-slot encoder discs |
| Tilt control           | MPU6050 accelerometer                              |
| Remote display         | 1.8-inch ST7735 TFT                                |
| Power                  | 2 × 18650 batteries in the car and 2 in the remote |
| Design and programming | EasyEDA, FreeCAD and Arduino C++                   |

## How the Car Works

![The two Arduino Nanos, motor terminals and wiring under the clear chassis plate](Media/Photos/4-Car_Inside.png)

When I tried to handle the sensors, radio traffic and motor timing on one Nano, the car was slow to respond. I split those jobs between two Nanos on the car and used a third in the remote. The two on the car communicate over a serial link at 115,200 baud.

| Arduino Nano                                                         | What it does                                                                                                                                                |
| -------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [Autodrive](Code/CarPart/Autodrive_Nano/Autodrive_Nano.ino)          | Reads the five distance sensors, both wheel encoders and the car battery. Chooses a direction in Autodrive and sends telemetry to the remote in every mode. |
| [Motor controller](Code/CarPart/Controller_Nano/Controller_Nano.ino) | Receives wireless commands, switches between manual and autonomous control, drives the motors, sounds the horn and checks both motor drivers for faults.    |
| [Remote](Code/RemotePart/Remote_Nano/Remote_Nano.ino)                | Reads the controls and tilt sensor, sends commands to the car, monitors the remote battery and draws the display.                                           |

## Operating Modes

- **Joystick.** Move the stick to drive forward, reverse or turn. Let it return to the center to stop.
- **Tilt.** With the car connected and Autodrive off, hold the main button for one second. Tilt the remote to drive or turn. Hold the button again to return to joystick control.
- **Autodrive.** Flip the Autodrive switch to let the car steer using its ultrasonic sensors. The power knob still controls how fast the motors run.

In manual mode, the motor controller stops the motors after one second without a command from the remote. In Autodrive, the car can keep moving if the radio link drops.

## Remote Controller

![The 3D-printed remote with its distance monitor, joystick, power knob and switches](Media/Photos/3-Remote.png)

I programmed two screens for the remote. A short press of the main button switches between them while the car is connected.

- **Dashboard.** Three gauges show motor power, RPM and estimated speed in km/h. The screen also shows the active modes and both battery estimates.
- **Distance monitor.** Five color-coded readings surround a drawing of the car. Their positions match the sensors on the chassis, so I can see which side is closest to an obstacle.

Press the joystick to sound the horn. While the remote is waiting for a connection, press the main button to open the built-in controls tutorial. Once connected, the display briefly announces changes to tilt mode and Autodrive.

## Autodrive Logic

1. **Scan.** The car reads all five sensors in sequence, staggering the pings to reduce interference.
2. **Stop.** It stops when the center sensor reads less than 35 cm or either angled front sensor reads less than 25 cm.
3. **Choose a direction.** It compares the two side readings and turns toward the side with more space. If the readings are equal, it turns right.
4. **Resume.** Once all three front readings clear their thresholds, the car stops turning and drives forward again.

## What I Learned

- **PCB design and soldering.** Loose jumper wires on the breadboard kept interrupting my tests. I learned to lay out my own boards in EasyEDA and solder the components in place.
- **3D modeling and printing.** I used FreeCAD to design the case and lid around the remote PCB, lining up the openings with the display, joystick, switches and power knob.
- **Programming.** I wrote the three Arduino sketches from scratch. The hardest part was getting the three Nanos to talk to each other without noticeable lag. I learned how to divide the work and decide which readings each Nano needed to send.

## Why I Built This

I started working with electronics in 2022, when I was 10. After building a few small breadboard projects, I wanted to see if I could design an entire system, from the circuit boards inside the car to the remote in my hands.

A lot of the work is hard to see in the photos. I spent time tracking down voltage drops, fixing loose connections and figuring out why the car sometimes took too long to respond. By the time I finished the MM-01 in October 2025, it was the most complex project I’d built.

## License

The MM-01 is licensed under [CC BY-NC-SA 4.0](LICENSE.md). See the [commercial licensing information](LICENSE.md#commercial-use--custom-licensing) to request permission for commercial use.

## Credits

Designed, built and programmed by **Monzer Qais Sharabe**.
