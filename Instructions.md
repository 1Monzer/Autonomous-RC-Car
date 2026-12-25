# Building the MM-01

The MM-01 uses three Arduino Nanos. Two sit on the car PCB and one sits in the remote. Program and label each Nano before soldering so the two car boards are easy to tell apart.

[Parts list](Hardware/Components_List.md) · [Photos](Media/Photos/) · [Full video request](Media/Videos/) · [License](LICENSE.md)

## Build checklist

- [ ] [1. Gather the components](#1-gather-the-components)
- [ ] [2. Order the PCBs](#2-order-the-pcbs)
- [ ] [3. Print the remote enclosure](#3-print-the-remote-enclosure)
- [ ] [4. Program the three Arduino Nanos](#4-program-the-three-arduino-nanos)
- [ ] [5. Solder the components](#5-solder-the-components)
- [ ] [6. Assemble the car](#6-assemble-the-car)
- [ ] [7. Assemble the remote](#7-assemble-the-remote)
- [ ] [8. Operate the MM-01](#8-operate-the-mm-01)

## 1. Gather the components

Check the contents of your chassis kit before buying the encoder discs and battery holder separately.

### Car

| Qty | Component                                                                |
|:--- | ------------------------------------------------------------------------ |
| 1   | 12 mm passive buzzer, 5 V                                                |
| 5   | KF301-2P two-pin screw terminal blocks                                   |
| 2   | DRV8833 motor drivers                                                    |
| 2   | NRF24L01 radio modules                                                   |
| 1   | Green LED, 5 mm through-hole                                             |
| 1   | Red LED, 5 mm through-hole                                               |
| 2   | 1 kΩ resistors                                                           |
| 2   | Arduino Nanos (ATmega328P)                                               |
| 5   | HC-SR04 ultrasonic sensors                                               |
| 2   | LM393 slot-type optical RPM sensor modules                               |
| 2   | 20-slot encoder discs compatible with the LM393 sensors and motor shafts |
| 1   | L7805CV 5 V regulator                                                    |
| 2   | 1.6 kΩ resistors                                                         |
| 1   | MTS-102 mini toggle switch (SPDT)                                        |
| 2   | 47 µF capacitors, 16 V                                                   |
| 2   | 470 µF capacitors, 25 V                                                  |
| 1   | 4WD smart car chassis kit                                                |
| 2   | 18650 batteries                                                          |

### Remote

| Qty | Component                           |
|:--- | ----------------------------------- |
| 1   | Arduino Nano (ATmega328P)           |
| 1   | Green LED, 5 mm through-hole        |
| 1   | 1 kΩ resistor                       |
| 1   | 10 kΩ rotary potentiometer, 5 V     |
| 1   | R13-507 push button                 |
| 1   | KY-023 joystick                     |
| 2   | 1.6 kΩ resistors                    |
| 1   | Red two-pin screw terminal block    |
| 1   | 470 µF capacitor, 25 V              |
| 2   | MTS-102 mini toggle switches (SPDT) |
| 1   | NRF24L01 radio module               |
| 1   | 47 µF capacitor, 16 V               |
| 1   | 1.8-inch ST7735 TFT display         |
| 1   | MPU6050 module                      |
| 2   | 18650 batteries                     |

### Additional assembly materials

- A holder for two 18650 batteries in the remote and a compatible holder for the car if the chassis kit does not include one
- Four screws up to 6 mm long for the remote PCB and four up to 28 mm long for the lid
- Hookup wire for the motors, sensors and battery holders

## 2. Order the PCBs

The car and remote each need one PCB. Use the PDFs to check the connections and the Gerber ZIP files to order the boards.

| Board  | Schematic                                                                                    | Manufacturing files                                                             |
| ------ | -------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------- |
| Car    | [Car schematic (PDF)](Hardware/CarPart/Schematics/Car%20Controller%20Schematics%20REV_1.pdf) | [Car Gerbers (ZIP)](Hardware/CarPart/PCB/Car%20Controller%20REV_1.zip)          |
| Remote | [Remote schematic (PDF)](Hardware/RemotePart/Schematics/Remote%20Controller%20REV_1.pdf)     | [Remote Gerbers (ZIP)](Hardware/RemotePart/PCB/Remote%20Controller%20REV_1.zip) |

## 3. Print the remote enclosure

Print one [Case.3mf](3D%20Printing/Case.3mf) and one [Lid.3mf](3D%20Printing/Lid.3mf) in PETG.

Both projects include a Bambu Lab A1 mini profile with a 0.4 mm nozzle and 0.12 mm layers. For finer lettering, the original recommendation is a 0.2 mm nozzle or smaller. Select a profile that matches your printer and installed nozzle before slicing.

## 4. Program the three Arduino Nanos

### Set up the Arduino IDE

1. Open **Boards Manager** and install **Arduino AVR Boards**. All three sketches compiled with version **1.8.6**.
2. Choose **Tools → Board → Arduino AVR Boards → Arduino Nano**. Under **Tools → Processor**, select **ATmega328P** or the [bootloader option that matches your Nano](https://support.arduino.cc/hc/en-us/articles/4401874304274-Select-the-right-processor-for-Arduino-Nano).
3. Open **Tools → Manage Libraries**. Search for each library below, select the version and click **Install**. Accept any required dependencies. See the [Arduino Library Manager guide](https://support.arduino.cc/hc/en-us/articles/5145457742236-Install-libraries-in-the-Arduino-IDE) for details.

| Library                            | Version used for compilation | Used by                     |
| ---------------------------------- | ---------------------------- | --------------------------- |
| RF24                               | 1.4.11                       | All three Nanos             |
| NewPing                            | 1.9.7                        | Autodrive Nano              |
| Adafruit GFX Library               | 1.12.1                       | Remote display              |
| Adafruit ST7735 and ST7789 Library | 1.11.0                       | Remote display              |
| Adafruit BusIO                     | 1.17.2                       | Adafruit library dependency |

**SPI** and **Wire** come with Arduino AVR Boards. The remote reads the MPU6050 directly through Wire, so no separate MPU6050 library is needed.

### Upload one sketch per Nano

Connect one Nano at a time by USB, choose its port under **Tools → Port**, then open the matching sketch and click **Upload**. Label each Nano as you disconnect it.

| PCB position                        | Sketch                                                                  | Function                                                                                               |
| ----------------------------------- | ----------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------ |
| Car · Autodrive Arduino Nano        | [Autodrive_Nano.ino](Code/CarPart/Autodrive_Nano/Autodrive_Nano.ino)    | Reads the five distance sensors, wheel encoders and car battery. Sends driving commands and telemetry. |
| Car · Motor controller Arduino Nano | [Controller_Nano.ino](Code/CarPart/Controller_Nano/Controller_Nano.ino) | Receives remote commands and controls the motors and horn.                                             |
| Remote · Arduino Nano               | [Remote_Nano.ino](Code/RemotePart/Remote_Nano/Remote_Nano.ino)          | Reads the controls, sends commands and updates the display.                                            |

## 5. Solder the components

Disconnect USB and leave the batteries out while soldering. Match each Nano to its labeled position and check the orientation of the regulator, capacitors, LEDs and modules against the board markings and schematics.

The remote schematic shows two mounting options for **one KY-023 joystick**. Use the footprint that matches your joystick.

## 6. Assemble the car

1. Fit the four motors and wheels to the chassis. Mount one 20-slot encoder disc on each monitored shaft, one per side. Align each disc so it turns freely through its LM393 sensor slot.
2. With the upper chassis plate removed, position the PCB between the plates. Face the edge with three ultrasonic sensor connectors toward the front.
3. Match the four pairs of motor leads to the front-left, front-right, back-left and back-right outputs in the car schematic. Connect the encoders to **Left RPM Sensor** and **Right RPM Sensor** on the PCB.
4. Point the center HC-SR04 straight ahead. Angle the two front corner sensors outward and face the other two sensors to the left and right. Match each sensor's VCC, TRIG, ECHO and GND pins to its connector.
5. Secure the board and battery holder. Keep wires clear of the wheels and encoder discs. Check the battery terminal polarity and ground continuity before fitting the upper plate.

![Car PCB, motor terminals and wiring beneath the clear upper chassis plate](Media/Photos/4-Car_Inside.png)

[Front sensor placement](Media/Photos/5-Car.png) · [Assembled chassis and side sensor](Media/Photos/2-Car.png)

## 7. Assemble the remote

1. Place the empty battery holder in the case first. Route its leads to the remote PCB and check the terminal polarity.
2. Seat the board on the four mounting posts. Use the 1 mm guide holes and four screws no longer than 6 mm.
3. Lower the lid over the switches, button, display, joystick and power knob. Check that the controls move freely and that the lid does not pinch any wires.
4. Secure the lid with four screws up to 28 mm long using the 1 mm guide holes. Keep the screws accessible for battery changes.

![Assembled remote showing the labeled controls and distance display](Media/Photos/3-Remote.png)

## 8. Operate the MM-01

Start with **Autodrive** off and the joystick centered. Turn on the remote with the **Master** switch, then switch on the car. The remote opens the gauge screen when it receives data from the car.

| Control                                            | Action                                                                       |
| -------------------------------------------------- | ---------------------------------------------------------------------------- |
| Master switch                                      | Turns the remote on or off.                                                  |
| Autodrive switch                                   | Turns autonomous driving on or returns to manual control.                    |
| Joystick                                           | In joystick mode, move to drive or turn. Release to stop.                    |
| Joystick press                                     | Sounds the horn.                                                             |
| Button, short press while connected                | Switches between the gauges and the five distance readings.                  |
| Button, hold for one second while connected        | Toggles joystick and tilt steering for manual driving.                       |
| Button, short press while waiting for a connection | Opens or closes the controls tutorial.                                       |
| Power knob                                         | Adjusts motor power. The lowest setting still sends a nonzero power command. |

The screen calls the main button **button 3**. It is the button labeled **Button** to the left of the display. A distance of **60+** means the sensor reached its display limit or received no echo.

> 
