# The new drone

**Decided on 2026-12-28: we use FAST-LIVO2, with the parts it is made for.**

FAST-LIVO2 is how the drone knows where it is. It builds a 3D map of the world as it flies and
finds itself in that map. A target is a fixed point in the map.

It uses three things together:

- a laser scanner (LiDAR): distances all around, also in the dark
- a camera: what things look like
- a motion sensor (IMU): how it turns and speeds up

These need a small computer on board, and a bigger drone than the Crazyflie, which can carry only
about 15 g.

What happens:

1. Get every part and its specs, and write them here
2. Back up the current drone (the Crazyflie)
3. Build the new drone in 3D: every component, the wiring, the textures
4. Swap it in

Code: https://github.com/hku-mars/FAST-LIVO2

## Which drone it is

One lab, the MaRS lab in Hong Kong, made FAST-LIVO2 and two drones on the same frame:

- Their SUPER drone: frame, motors, battery, computer and an all-round scanner. Its CAD files are
  public (MIT licence), and ours is built on exactly those plates.
- The FAST-LIVO2 team's own drone: the same frame, with the camera, lens and timing board. Its
  scanner (Livox Avia) only looks forward.

Ours is the first with the camera of the second. The all-round scanner with this kind of camera is what the
same authors use in their lighter FAST-LIVO2 (arXiv 2501.13876).

How sure each figure is:

- [n]: from that source, listed at the end
- CAD: measured in the makers' own CAD files
- calculated: worked out from sourced figures
- estimate: not published anywhere we found

## The whole drone

| What | Figure | From |
|---|---|---|
| Motor to motor, diagonally | 280 mm | CAD, [1] |
| Motors ahead/left of the middle | 99 mm / 99 mm | CAD |
| Across, propeller tip to propeller tip | 376 mm, 458 mm diagonally | calculated |
| Height, feet to top of the scanner | 206 mm | CAD |
| Weight | 1718 g | calculated, table below |
| Most thrust | 4 x 2361 g = 9.44 kg | [5] |
| Thrust to weight | 5.5 (the makers state over 5.0) | calculated, [2] |
| To hover, per motor | 429 g, 2.85 A, 8890 rpm | calculated from [5] |
| All the current in a hover | about 13.5 A | calculated |
| Flying time | about 12 min on 80 % of the battery | calculated |
| Turning inertia x, y, z | 0.0076, 0.0103, 0.0098 kg m2 | calculated |

The makers' own version weighs about 1.5 kg without the camera [3].

## How it is put together

Measured from the underside of the main plate, upwards. x is ahead, y is left.

| Height, mm | What |
|---|---|
| 48 to 109 | Scanner, four M3 screws, 48 x 36 mm apart |
| 45 to 48 | Top plate |
| 42 to 45 | Camera bracket under its front edge |
| 8 to 47 | Camera and lens, looking ahead, lens front 143 mm ahead of the middle |
| 5 to 45 | Four 40 mm posts, 115 x 115 mm apart |
| 16 to 43 | Computer on four 11 mm posts, 95 x 90 mm apart, fan up, sockets to the left and right |
| 0 to 5 | Main plate |
| 0 to -21 | Motors, hanging under the arms, shafts down |
| -24 to -32 | Propellers |
| -5 to -23 | Motor controller, flight controller under it, 20 x 20 mm apart |
| 0 to -30 | Four 30 mm posts, 81 x 45 mm apart |
| -30 to -32 | Battery plate |
| -32 to -49 | Battery holder |
| -49 to -82 | Battery, its middle 30 mm behind the drone's: that balances the camera |
| -82 to -89 | Belly board: distance sensor and light, looking down |
| -32 to -97 | Legs, 15 mm longer than the battery |

Two things decide where the camera sits:

- The scanner looks down to 7 degrees below level: nothing may stand up beside it.
- The propellers reach 188 mm ahead. From here the camera does not see them, even in its corners.

## Weight

| Part | Grams | From |
|---|---|---|
| Battery | 433 | [8] |
| Scanner | 265 | [4] |
| Computer with cooler, memory, disk | 250 | estimate, fits the makers' 1.5 kg |
| Motors, 4 x 46.6 | 186.4 | [5] |
| Main plate | 119 | CAD volume, carbon 1.55 g/cm3 |
| Wires and plugs | 70 | estimate |
| Lens | 65.8 | [12] |
| Camera | 56 | [11] |
| Top plate | 42 | CAD volume |
| Propellers, 4 x 9.7 | 38.8 | [6] |
| Battery holder, printed | 37 | CAD volume, 1.25 g/cm3 |
| Posts | 26 | estimate |
| Screws | 20 | estimate |
| Legs, 2 x 8.9 | 18 | CAD volume |
| Power module | 15 | estimate |
| Motor controller | 14 | [7] |
| Battery plate | 12 | CAD volume |
| Camera bracket | 9 | calculated |
| Timing board | 9 | [14] |
| Light strips | 8 | estimate |
| Flight controller | 6.5 | [9] |
| Lights and the tray of the small boards | 11 | estimate |
| USB serial board | 4 | estimate |
| Receiver | 2.5 | [10] |

## Frame

All CAD [1]. Carbon plates, screws M3.

- Main plate: 226 x 226 x 5 mm, 76.8 cm3. Motor pads 28 mm across, four holes on a 19 mm circle
- Top plate: 131 x 125 x 3 mm, 27.0 cm3, an X with open sides. Five holes 10 mm apart along the front and the back edge
- Battery plate: 105 x 56 x 2 mm (its file is called 3 mm), window for the cables
- Legs: two arches of 4 mm, 75 mm wide at the feet, 65 mm high
- Battery holder: printed, 95 x 56 x 17 mm. The legs screw onto its two ends, holes 17 mm apart
- Posts: 4 x 40 mm and 4 x 30 mm, M3

## Scanner: Livox Mid-360

All [4]; shape from its CAD file.

| What | Figure |
|---|---|
| Size | 65 x 65 x 60 mm, 73 mm with its plug |
| Weight | 265 g |
| Looks | 360 degrees around, from 7 below to 52 above level |
| Reach | 40 m on a 10 % surface, 70 m on 80 %, in bright sun (100 klux). Less near the upper edge |
| Blind up close | under 0.1 m; 0.1 to 0.2 m is not guaranteed |
| Precision (1 sigma) | 2 cm at 10 m, 3 cm at 0.2 m, better than 0.15 degrees |
| Points | 200,000 a second, 10 sets a second, never the same pattern twice |
| Density | about 40 lines; 0.1 s gives about 32 lines, 0.5 s about 70 % of the view |
| Laser | 905 nm, Class 1 eye safe, beam 25.2 x 8 degrees |
| False points | fewer than 1 in 10,000 |
| Motion sensor inside | ICM40609, 200 a second, 11.0, 23.29, -44.12 mm from the scanner's own middle |
| Its middle | on the axis, 39.5 mm above its bottom |
| Power | 9 to 27 V, 6.5 W, 18 W for the first 8 s when cold, up to 14 W heating itself |
| Works at | -20 to 55 C, IP67 |
| Mounting | four M3 holes, 5 mm deep, 48.0 x 36.0 mm apart; 10 mm of free air around |
| Plug | M12, 12 pins; network 100BASE-TX, address 192.168.1.1xx |

## Camera: Hikrobot MV-CA013-21UC

- Sensor PYTHON 1300, 1/2 inch, colour, the whole picture at once (global shutter) [11]
- 1280 x 1024 pixels of 4.8 um, up to 210 a second [11]; FAST-LIVO2 takes 10 a second, in step with the scanner [13]
- Exposure 65 us to 10 s, gain 0 to 15 dB, range 59.6 dB, at best 39.8 dB over its noise [11]
- 29 x 29 x 30 mm, 56 g, C-mount, USB 3, 3 W from the USB plug [11]
- Screw holes: 3 x M3 and 4 x M2 on its sides, 3 mm deep [11]
- Socket of 6 pins: 1 power, 2 trigger in, 3 free in/out, 4 trigger out, 5 trigger ground, 6 ground

## Lens: Hikrobot MVL-HF0628M-6MPE

- 6 mm, F2.8 to F16, for 1/1.8 inch, C-mount (17.526 mm) [12]
- 39 mm across, 32.5 mm long, 65.8 g, front thread M37.5 x 0.5 [12]
- Bends the picture by only 0.103 %, sharp from 0.1 m [12]
- On this camera it sees 70.6 x 68.5 degrees [2b]; by its sizes 54.2 x 44.5 of that is
  1280 x 1024 pixels at 6 mm, so **the paper's figure does not fit this lens**. We use the size of
  its own calibration file: 1293.6 pixels focal length, 52.7 x 43.2 degrees [13]

## Computer: Intel NUC 12 Pro, NUC12WSBi7

All [15] unless noted.

- Core i7-1260P (12 cores, 28 W), two DDR4 memory slots, up to 64 GB
- Board 104.1 x 101.6 mm; 15.46 mm of cooler above it, 10.05 mm of sockets below, 27.07 mm in all
- Mounting holes 95.0 x 90.55 mm apart: exactly those of the main plate
- 12 to 20 V, 10 A at most, by a round plug (5.5/2.5 mm) or a 2 x 2 Molex Micro-Fit plug, which we use
- Back: power, HDMI, network 2.5 Gbit, USB 3.2 + USB 2, HDMI, two Thunderbolt 4
- Front: two USB 3.2, headphones, power button
- FAST-LIVO2 on the next model up (i7-1360P, 32 GB): 53 ms per picture and scan, planning 8 ms,
  steering 18.5 ms [2b]
- **At 12 V it is on its lowest limit**, so the power module must hold 12 V under load

## Motors: T-Motor F90 2806.5, KV1300

All [5]. 33.4 mm across, 34.7 mm with its shaft, 4 mm shaft, 12 coils and 14 magnets, 76 mOhm,
three leads of 230 mm, 20 AWG, 46.6 g, 0.95 A idle at 10 V, 45.1 A or 1059 W for 60 s.

With the HQ 7x4x3 propeller at 24 V, by its maker:

| Throttle | Thrust, g | Volts | Amps | rpm | Watts | g/W |
|---|---|---|---|---|---|---|
| 30 % | 353.46 | 24.24 | 2.14 | 8192 | 51.97 | 6.80 |
| 35 % | 478.74 | 24.22 | 3.31 | 9342 | 80.15 | 5.97 |
| 40 % | 596.38 | 24.19 | 4.55 | 10488 | 110.13 | 5.42 |
| 45 % | 758.30 | 24.15 | 6.71 | 11716 | 162.08 | 4.68 |
| 50 % | 947.57 | 24.10 | 8.83 | 12801 | 212.90 | 4.45 |
| 55 % | 1131.80 | 24.06 | 11.29 | 13891 | 271.71 | 4.17 |
| 60 % | 1290.19 | 24.01 | 14.27 | 14807 | 342.61 | 3.77 |
| 70 % | 1585.74 | 23.90 | 20.64 | 16402 | 493.17 | 3.22 |
| 80 % | 1865.32 | 23.78 | 27.73 | 17739 | 659.40 | 2.83 |
| 90 % | 2210.20 | 23.63 | 36.73 | 18865 | 867.82 | 2.55 |
| 100 % | 2360.61 | 23.48 | 45.11 | 19617 | 1059.16 | 2.23 |

It is 96 C after a minute of full throttle.

## Propellers: HQProp 7X4X3, light grey

7 inch (177.8 mm), pitch 4 inch, 3 blades, polycarbonate, 9.7 g, middle 13.5 mm across and
6.8 mm thick [6]. Its hole is 5 mm and the motor's shaft 4 mm: a ring fills the gap. Neighbours turn
opposite ways.

## Motor controller: T-Motor F60A mini, 4 in 1

36 x 47 mm, 14 g, holes 20 x 20 mm, 60 A per motor (70 A in bursts), 3 to 8 battery cells, BLHeli_32,
16 to 96 kHz, reports back. Comes with a 35 V 470 uF capacitor, an XT60 plug and the cable to the flight controller [7].
Height 6 mm (estimate).

## Battery: DualSky 3300 mAh, 6 cells

140 x 44 x 33 mm, 433 g, 22.2 V (25.2 V full), 73.3 Wh, 50 C or 165 A, 12 AWG, XT60 [8].
All four motors at full throttle take 180 A, so the last tenth of the throttle is only for moments.
The shop's code (HED) and the makers' (XP-3300HED) match but for the first letters.

## Flight controller: NxtPX4 v2

27 x 32 x 8 mm, 6.5 g, holes 20 x 20 mm, STM32H743 at 480 MHz, two BMI088 motion sensors, SPL06 air
pressure, 3 to 6 cells, gives 5 V and 12 V at 2.5 A each, USB-C, microSD, 8 motor outputs, 7 serial
ports [9]. Runs PX4. It tells the computer 200 times a second how it moves; the computer steers 100
times a second [2b].

## Small parts

- Receiver: Radiolink R12DSM, 30 x 15 mm, 2.5 g, 4.8 to 6 V, 45 mA, SBUS, two antennas [10].
  For a person to take over with a remote
- Power module: CKCS CK2416, battery to 12 V, 12 A (16 A only at 5 V), up to 24 V in by its sellers.
  **A full battery gives 25.2 V: too much on paper.** A real build needs one for 30 V. Size 36 x 24 x 10 mm (estimate)
- Timing board: STM32F103C8T6, 53 x 23 mm, 9 g [14]. Gives scanner and camera the same clock
- USB serial board: CP2102, 20 x 15 mm (estimate). Tells the computer that time

## Ours, on top

The makers' drones do not have these. Places and weights are estimates.

- Belly board: the 3D distance sensor of the Crazyflie (VL53L5CX, 8 x 8 distances, 45 degrees, 4 m) and
  the lower light. The scanner looks only 7 degrees down, so what is right below it would not be seen
- Front light, beside the camera: the camera needs light in the dark. Scanner and map do not
- Both lights are the ones we had: Cree XQ-E, 110 lumen, 0.35 A

## Wiring

| From | To | How |
|---|---|---|
| Battery | Motor controller | XT60, 12 AWG, red and black, capacitor across |
| Battery lead | Power module | 16 AWG, red and black |
| Power module | Computer | 12 V, 16 AWG, 2 x 2 Micro-Fit |
| Power module | Scanner, pins 1, 9 (+) and 2, 3 (-) | 12 V, red and black |
| Motor controller | Each motor | three black leads, 20 AWG, along the arm, cable ties |
| Motor controller | Flight controller | 8-wire plug: battery voltage, ground, 4 motor signals, current, telemetry |
| Flight controller | Computer | serial to USB, TELEM port |
| Receiver | Flight controller | 5 V, ground, SBUS |
| Scanner, pins 4 to 7 | Computer, network socket | white/orange, orange, white/green, green |
| Camera | Computer, USB 3.2 | USB 3 Micro-B |
| Timing board PB5 | Scanner pin 8 | one pulse a second, 3.3 V, white/purple |
| Timing board PA1 | Camera pin 2, ground on pin 5 | picture trigger, 10 a second |
| Timing board PA9 | USB serial board | the time, as text (GPRMC) |
| USB serial board | Computer, USB | USB |
| Flight controller, 5 V | Belly board, front light | 5 V, ground, two data wires |

Scanner pins not used: 10 (time in, gray/white), 11 (gray), 12 (purple).

## What FAST-LIVO2 does with it

- One set of scanner points and one picture, 10 times a second [2b]
- Map of small cubes, 0.5 m, split up to three times; each remembers its flat surface and small pieces of picture, 8 x 8 pixels [2b, 13]
- Off by 4.4 cm on average in its tests, 4.6 cm in a large dark room [2b]
- Back at the start of a round trip, off by less than 1 cm [2b]

## In the simulator

- Motors, battery, weights and shapes: the figures above
- Scanner: worked out on the room's real shapes, 10 times a second, with its real reach, errors and blind spot. The
  network gets the nearest thing in each of 48 x 8 directions, up to 6 m
- 3D map: every point of the scanner is put where the drone believes it to be, and stays, as in FAST-LIVO2. The network gets it over
  the camera's picture, as how far away everything is. In Play 200,000 points a second, in training 15,360
- Where the drone thinks it is: off by what FAST-LIVO2 was measured to be off. The program itself is
  not run: it takes a whole computer per drone, and we train dozens at once. On the real drone it runs
- Camera: the whole picture in colour, shrunk to 100 x 80, through this lens, 30 pictures a second. FAST-LIVO2 takes every third, so on the real
  drone the timing board gives the camera 30 pulses a second
- How fast the motors follow: calculated from their resistance and weight, about 25 ms
- Air drag: estimate

## Sources

1. CAD files and parts list: https://github.com/hku-mars/SUPER-Hardware
2. SUPER, the paper: Science Robotics 2025, "Safety-assured high-speed navigation for MAVs". 2b. FAST-LIVO2: https://arxiv.org/abs/2408.14035
3. About 1.5 kg: news pages on that drone (uasvision.com, lidarnews.com)
4. https://www.livoxtech.com/mid-360/specs and its user manual of 2024-04-25
5. https://www.ligpower.com/product/f90-fpv-motor.html
6. https://hqprop.com, p0133
7. https://www.getfpv.com/t-motor-mini-f60a-3-8s-blheli-32-4in1-esc-20x20.html, racedayquads.com, pyrodrone.com
8. modelflight.com.au, DualSky 3300 mAh 6S HED
9. micoair.com, NxtPX4v2 manual
10. radiolink.com, R12DSM
11. https://www.maxxvision.com/downloads/Cameras/USB30/Hikrobot/Hikrobot_MV-CA013-21UMUC.pdf
12. https://www.maxxvision.com/downloads/Objektive/Entozentrisch/Hikrobot/OE_Hikrobot_MVL-HF0628M-6MPE.pdf
13. Camera, timing and calibration: https://github.com/xuankuzcr/LIV_handhold and FAST-LIVO2's own settings
14. https://stm32-base.org/boards/STM32F103C8T6-Blue-Pill, tinytronics.nl
15. NUC12WS Technical Product Specification 1.6, dlcdnets.asus.com
