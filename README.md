# drone-nn

Trains a neural network to fly a Crazyflie 2 in MuJoCo, in nine stages from taking off
to coming down on three motors.
The app looks and works like xmen-nn.

New here? [CONTRIBUTING.md](CONTRIBUTING.md) says how to set it up on your own computer.

## Launch

```bash
~/Projects/neural-networks/drone-nn/manager
```

Or "Drone NN" in x-commander. Training only starts from the blue play button.

## Folders

- `manager`, `manager.py`: the launcher and the app window
- `gui/`: the Trainer and Play tabs and shared widgets
- `gui/room_view.py`: looking around in a shuffled room, drawn by our own engine (`~/Projects/engine`, which has to be built)
- `gui/room_maker.py`: which program makes the rooms: our own (`~/Projects/engine/maker`, built with `cmake -B build -G Ninja && ninja -C build` there), or Blender when a model has changed
- `gui/nice_view.py`: the preview's nice view, drawn by the same engine
- `flying/`: our C++ for the engine: the drone, its flying, camera and sounds, the things you can knock over, and the preview's drones
- `nice_rooms/`: the last 5 rooms of the nice view, about 80 MB each; can be deleted
- `shuffled/`: the room on screen and the one made ahead; older ones are deleted
- `preview/`: the live picture: `worker.py` flies and draws, `camera.py` is the free camera
- `trainers/flight/train.py`: the training process the app starts
- `drone_nn/crazyflie.xml`: the drone, camera deck, target and ground
- `drone_nn/hardware.py`: how the real motors, battery, sensors and lights behave
- `drone_nn/flight.py`: the flying: starts, targets, wind, failing motors, landing, rewards, crashes
- `drone_nn/stages.py`: the training stages and the values each starts with
- `drone_nn/room_light.py`: how the light in a room changes; the engine's `daylight.cpp` is the same for the Play tab
- `drone_nn/surroundings.py`: which settings each environment has; `gui/surroundings.py` shows them
- `drone_nn/rooms.py`: the pool of random rooms to fly in; `drone_nn/room_view.py` draws them
- `drone_nn/heads.py`, `drone_nn/dress.py`: the droid heads and the colours the preview's drones can have
- `drone_nn/eyes.py`: what each drone's camera sees, for the network
- `drone_nn/policy.py`, `ppo.py`, `trainer.py`: the network and how it learns
- `drone_nn/config.py`: every default setting
- `models/flight/`: `latest.pt` and `best.pt`; `models/backups/`: backups
- `assets/bitcraze_crazyflie_2/`: MuJoCo Menagerie's model, unedited (MIT license)

App settings are in `~/.config/drone-nn/`. The Python packages are in this project's `.venv`, see
`requirements.txt`. (On the owner's computer torch and PySide6 come from `neural-networks/shared-venv`, linked by a `.pth` file.)

## Play

Random rooms to look around in, made from the models in `~/Projects/asset-library/`.
Training can fly in the same kind of rooms, see below.

- Shuffle: another random room. The first takes about 10 to 25 seconds, then one is always
  made ahead
- Right mouse button held: look around, and fly with W A S D, Space or E up, Ctrl or Q
  down. Shift flies faster; the wheel changes the speed of whichever of the two is in use
- F: the view over the whole screen, and back (Esc also goes back)
- M: fly the drone, or go back to looking around. The drone waits where you left it

### Things that move

Cans, cups, packets and paper can be knocked over, and the propellers blow the light ones away. They fall, roll, push each
other and stay where they end up until the next Shuffle. Hanging bulbs and cables swing. Everything else stays put. This is only
in Play: in training nothing moves, and touching anything but the floor is a crash.

What lies still costs nothing. How much air the propellers move comes from their thrust; how slippery and springy things are is our own estimate.

### Flying the drone

| Xbox controller | Simple controls | Standard controls |
|---|---|---|
| Left stick | leans it forward, back, left and right for as long as it is held | up and down, turn left and right |
| Right stick | left and right turn it, up and down climb and sink; up also switches it on. Seen from behind, up and down tilt the camera instead, and it stays there (the triggers climb and sink) | flies forward, back, left and right |
| Right / left trigger | up / down, faster the further you press; right also switches it on | up to the full top speed / slower |
| Bumpers | seen from behind, RB zooms in and LB out; through the drone's camera they turn left and right | the same |
| A, held | extra acceleration the way you steer, or else the way it is going: leans up to 46 degrees with the power to match, up to half as fast again as the sliders | the same |
| Left / right stick pressed in | the front / bottom light on or off, also with the motors off. They are off until you press, and off again after B | the same |
| Start | switches the drone on or off | the same |
| Back | from behind, or the drone's camera (as V) | the same |
| B | back on the floor at the start, off, with a full battery | the same |

- The drone starts on the floor, switched off. Enter does the same as Start; off in the air, it falls
- Flying or looking around, the view, the controls and the loudness are remembered
- Sliders on the right: the top speed ahead and back, and sideways (strafing), 0.5 to 6 m/s
  each, and the turning speed, 30 to 360 degrees a second. All are remembered
- How far the view is from the drone, 9 cm to 3 m, is remembered
- Switched off and seen from behind, both sticks look around the drone, up and down too
- "Invert camera up / down", on the left: which way the right stick tilts the camera seen from behind. Remembered
- C: the simple controls or the standard ones (what drone pilots call mode 2)
- The drone casts a shadow from the sun and from the four lamps that matter most where it is, and
  darkens what it is close to. The lamps are found from what glows in the room
- S and Shift+S: the propellers louder and quieter, 0 to 100%
- V: through the drone's own camera, which it starts with, or from behind. Right mouse button: look around the drone
- Let go of everything and it levels out, stops and keeps its height
- Standing on something the propellers turn slowly; going up takes off again
- A hit harder than 2.4 m/s, or landing on its back, cuts the motors. Start switches
  them on again, but not on its back: then B
- It flies with the figures of `drone_nn/hardware.py` (motors, drag, lift near surfaces) and
  touches the room's own triangles. The battery runs down as the real one
  does: about three and a half minutes of hovering, less when flying hard. Empty, the motors stop
- The battery shows at the top left, orange below 20%
- The drone's camera is the AI-deck's: 320 x 320 grey pixels, 87 degrees, its own exposure,
  noise, and rows read one after another
- Sounds are made on the spot from the real motor speeds; there are no sound files

`gui/gamepad.py` reads the controller; in `flying/`, `visit.cpp` has the modes and
cameras, `flight.cpp` the flying, `things.cpp` the things that move and `sound.cpp` the sounds.

Its soft light is worked out for every time of day at once, with the sky, the sun
and each kind of lamp apart (`glow.py` in the asset library); sunlight, the light of the lamps, their shadows, shine and glass are
drawn live. So another time of day fades in over about 3 seconds, in the same room. Only what is in view is drawn, and simpler copies of what is far away. Short grass is drawn blade by blade around the camera. The view runs on the NVIDIA chip (`DRONE_NN_GPU=default`
turns that off) and draws less sharply while moving if it falls under 55 FPS.
`gui/mouse_lock/build` rebuilds the part that holds the mouse in place.

## Training stages

"Training stage" at the top of the Trainer tab says what the drones learn. Nothing moves on by
itself: switch when you feel a stage is mastered. The same network carries on.

| Stage | What | Starts |
|---|---|---|
| 1 Take off, hover and face the next spot | 0.5 m above where it stood, 3 s while turned towards a random spot nearby, at any height; then another spot | on the floor |
| 2 Hover at a random height | 0.3 m up to 2 m, 5 s | on the floor |
| 3 Fly to a point and hover | up to 1 m away, 3 s | on the floor |
| 4 Several points in a row | up to 3 m apart | on the floor |
| 5 Wind and rough starts | the same in up to 2 m/s wind | half on the floor, half in the air, tilted up to 35 degrees and drifting |
| 6 A weak motor | one loses up to 25% of its thrust, from the start or during the flight; one flight in five keeps four good motors | on the floor |
| 7 Points behind things | up to 4 m away and out of sight, with a way round | on the floor |
| 8 Land and switch off | within 15 cm of a spot on the floor up to 2 m away | in the air |
| 9 A dead motor | one stops 0.3 to 1.5 s into the flight: come down and switch off | in the air |

- In stages 1 to 7 the drone is told where the next spot is, and earns a little for facing where it
  flies, and once there the next spot. It can only turn left and right for that. Only stage 1 needs
  it (within 15 degrees) to count as reached
- "Practise earlier stages": how many flights repeat an earlier stage, 20% to begin with. They
  do not count in the numbers on screen, nor for the best model
- Every stage keeps its own Environment values, rewards and penalties. "Reset stage" puts them
  back. The environment with its settings and the number of drones are shared
- Standing on the floor is allowed. Touching it faster than 0.6 m/s or tilted more than about 45
  degrees is a crash; with a dead motor 1 m/s and 60 degrees
- Landed means standing still on the floor with every motor off for the hold time. That ends the flight
- The network is not told that a motor is weak or dead

Our own choices, not measured: how weak a motor gets, and how hard a landing may be. The drag that
slows a spinning drone is not simulated, so with a dead motor it spins faster than a real one. Its
gyroscope reads at most 2000 degrees a second, as the real one.

## The preview

A world of its own, apart from training: one room that stays the same until you ask for
another. Only the first stage has its time limit here; in the others a flight goes on until a crash, a
landing or an empty battery.

- On/off: off, nothing is flown or drawn. It is always off when the app starts. It also rests
  while its tab is not on screen
- Restart: a new flight for every drone
- Pause (P): everything stands still, the propellers too, while you can still fly around
- Target size: how wide the targets are drawn, in cm. How close counts as reached stays the same
- Sound (S and Shift+S, while the right button is not held): how loud the propellers are, made as in the Play tab, in the
  plain and the nice view. With all drones you hear the eight nearest. Bumps stay as loud; at 0% there is no sound
  at all. `gui/preview_sound.py` makes it, with a page nobody sees
- Top left: the drone's battery, as in the Play tab. Each flight starts with 15 to 100% in it. Not with all drones
- Bottom right: the points of the flight you are watching so far (with all drones, their average), those of
  the last flight, and the average per flight in training, as in its tile. With one drone also the time left in the first
  stage, or else how long the battery lasts at the power it uses
- New room: another random room. New start (first stage only): another place to take off from. Same future point (first stage only): the next spot is in the same place every flight.
  Both are remembered
- In the first stage every drone always starts from its own same place. In training it is random
- All drones: as many copies of the latest network as "Drones at once", passing through each other
- Best or latest drone: one drone, with that network. Without a saved model it is an untrained one
- Show targets: where each drone must fly to, and with one drone the next spot, small and white. Show lines: a line from each drone to its target
- Drone view (V): what the drone's camera sees, with an orange ring where the target is, or in the first stage the next spot. The
  network does not get the ring. Plain or nice, it has the real camera's bent lens, blur, grain and exposure
- Otherwise you fly around freely, with the Shuffler's controls. Your place is remembered
- F: the whole screen, and back (Esc also goes back). While you fly around freely, the bottom left
  corner shows what the drone's camera sees; with all drones, that of the first one.
  "Mini view" turns that off
- Head and colours (folded away at the bottom): a droid's head on top of the drone, and a colour for each of its parts. Only for
  show: they weigh nothing and training does not have them. With all drones shown, their propellers
  keep the colours that tell them apart.
- Nice view: the same room drawn as in the Play tab. Blender makes it first, in
  about 20 seconds; until then you see the plain view. The network's own pictures stay the same.
  With all drones, only the first one has shadows from lamps; all have them from the sun and
  close to things. From 1.2 m away the others are drawn simpler
- What the nice view is doing, or why it could not start, shows above the list at the bottom right of the picture. It tries
  3 times. `__GLVND_DISALLOW_PATCHING` in `manager.py` must stay: without it the two views can lock each
  other out of the graphics card
- The flying runs in processes of its own (`preview/flyer.py`), 9 drones each at most

## Training in random rooms

Training is only in random workshops for now ("Environment" in the Trainer
tab). The code can still do open ground, but the app does not offer it.

- 200 rooms are kept in memory, never on disk. Every flight picks one at random; several drones
  can be in the same one without noticing each other. After 20 flights a room is replaced by a
  new one, made in the background. Training starts with 8; the rest follow while it runs
- Flights use the whole plot: they start in the building or the yard, often close to an open door or window, and targets
  can be on its other side. With one drone the preview's camera goes along when a flight starts on the other side of the walls
- A new room takes a few milliseconds: the items are ready made (`asset-library/parts/`) and
  only get chosen and placed. The placing rules are the ones the Play tab uses
- MuJoCo flies the drone. Lasers, touching and the air pushed back by surfaces are worked out
  on the room's own triangles (`asset-library/fast/fast.c`), not on simplified blocks
- Touching anything but the floor is a crash. Targets are in plain view of the drone, with
  space to fly straight there, except in stage 7
- Without "Nice view" the preview draws the room with live light that does not bounce, so it looks plainer than
  the Shuffler. Exposure adjusts itself, like a real camera's
- Left out: edge bevels under 5 mm. Window glass counts as solid for the distance sensors

## Settings per environment

Each environment has its own, remembered apart. A workshop has:

- Time of day: random, or one of ten from morning to moonlight
- Room light: random, or one of the kinds below
- Layout: random, or always one plain room, an L-shape, two rooms, side rooms, a corridor, dividing walls and pillars, or one of the four with a kitchen and bathroom (three to five rooms)
- Unusual light: with a random room light, how often it is anything but steady, 40% to begin with
- Room size: random, small or large
- Clutter: random, tidy or messy
- Garden: random, none, a bit of both or mostly garden
- Upkeep: random, neat, lived-in or overgrown
- Weather, only in Play: random, clear, clouds, six strengths of rain (light drizzle to insane rain), fog or fog banks. It changes in the room you are in, at any time of day. Training always has clear weather

They are in three places, which do not affect each other:

- Training: under Environment in the Trainer tab. Rooms that no longer fit are replaced; flights in them finish first
- The preview: folded away under "Environment" below the picture. "Same as training" is ticked to begin with
- The Play tab: on the left. Light, weather and time of day change in the room you are in, the rest from the next Shuffle

## How a room's light changes

A room has light from outside and light from its lamps, and either can change without the other.

- Steady: as the time of day has it
- Flickering: the lamps drop out a few times in a row, then hold for a while
- Dim: 3 to 30% of the lamps' light is left
- Fading on and off: from bright to almost nothing and back in 4 to 20 s
- Dark: night outside (0.01 to 3 lux in the room) and all lamps off
- Storm with lightning: the same, with a flash of 1 to 4 strokes every 2 to 10 s, 20 to 400 lux at its peak

When lamps flicker, dim or fade it is evening outside (0.3 to 60 lux), or else it would hardly show. A time of
day you chose stays. In training every drone has its own light in every flight; in the preview all share one, which
belongs to the room's number. All these figures are our own estimates.

Lightning lights up the room evenly from the windows; it has no sharp shadows. The view gets used to less light, but only partly,
so a dark room still looks dark.

## The drone

- Crazyflie 2.1 with Bitcraze's thrust upgrade kit: 7x20 mm motors, 51 mm propellers
- Mass: 32.5 g with the kit + 4.4 g AI-deck + 1.6 g Flow deck + 3.5 g for the six 3D sensors
  and their boards (estimate) + 1.5 g for the two lights (estimate) = 43.5 g
- Motors: 0.18 N each at most, 1.7 times its weight in total; hovering takes 0.11 N each
- Physics runs at 500 Hz; the network decides 100 times a second by default

Body frame: x forward, y left, z up. Motor order, seen from above:

| Motor | Place | Spins |
|---|---|---|
| m1 | front right | counterclockwise |
| m2 | rear right | clockwise |
| m3 | rear left | counterclockwise |
| m4 | front left | clockwise |

## The camera

A real part: the Bitcraze AI-deck 1.1, fitted under the drone.

- Sensor: Himax HM01B0, 320 x 320, monochrome
- Field of view: 87 degrees horizontal, 87 vertical, 115 diagonal
- Deck: 52 x 30 x 8 mm, 4.4 g including the camera
- Placed from the datasheet drawing; its height is our estimate

Sources: [AI-deck](https://www.bitcraze.io/products/ai-deck/),
[camera datasheet](https://www.bitcraze.io/documentation/hardware/ai_deck_mono_camera/ai_deck_mono_camera-datasheet.pdf)

The network sees through it. Every drone gets its own picture, 30 times a second, drawn on the
graphics card (`drone_nn/eyes.py`):

- 320 x 320 shrunk to 80 x 80 grey pixels, each the average of 4 x 4
- The wide lens bends the picture and darkens its corners
- It sets its own exposure from the middle of the picture, so it needs a moment after a change
  of light. In less light each row first collects light for longer, up to 21 ms, which blurs a moving picture more
- Rows are read one after another, which slants and blurs the picture while the drone turns
- Noise as in the sensor's datasheet: 38.7 dB at best, 64 dB of range, 70 dB amplified. Each camera has its own
  faint stripes
- After those 21 ms it amplifies, up to 24 times, noise and all. Darker than that, the picture stays dark
- A picture reaches the network 30 ms after it was taken
- It sees the room or the ground, the obstacles and the drone's own propellers as a blur, but
  not the target: that is not a real thing
- Over open ground the light, the floor and the surface of every obstacle differ per flight

These figures are what the AI-deck's own camera driver sets, with automatic exposure on, and what Himax
publishes for the sensor and its lens. Not published, so still estimates: how much light its lens lets through (90%),
the voltage of a full pixel (0.8 V), how quickly the exposure follows and the stripes. Sources:
[driver](https://github.com/GreenWaves-Technologies/gap_sdk/blob/ef8ee923dfb39cf2ef962d25e5bf69f8881ebfb3/rtos/pmsis/bsp/camera/himax/himax.c),
[sensor datasheet](https://www.uctronics.com/download/Datasheet/HM01B0-MWA-image-sensor-datasheet.pdf),
[lens datasheet](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/5458/HM01B0-ANA-00FT870.pdf),
[timing on the AI-deck](https://arxiv.org/abs/2601.07476)

On a real drone the image layers would run on the AI-deck's own processor and send their 64
numbers to the flight processor. That program does not exist yet.

The preview's camera view is a sharper one, for you to look at. Learning from pictures is heavy
work, so training always runs on the graphics card.

## The lights

Two small white LEDs, for the dark: one ahead beside the camera, one down behind the Flow deck.
Like the 3D sensor boards, these do not exist yet: a real drone needs them made.

- LED: Cree XLamp XQ-E High Intensity, 1.6 mm square and 0.8 mm high, 110 lumens each at 0.35 A. Both on take about a fifth more current than hovering alone
- The front one is bare and lights all the camera sees. The lower one has a Carclo 10414 lens
  (9.9 mm square, 6 mm high, 0.4 g) and gives the Flow deck's motion sensor the light it needs (60 lux) up to
  about 1.8 m high
- They come on by themselves after 0.2 s under 100 lux, and go off after 3 s above 150 lux, so lightning
  or a flickering lamp does not keep switching them. The network is told whether they are switched on
- They fade when the battery sinks under 3.05 V and are out at 2.75 V
- In one flight in five (Light failure, under Environment) one fails, or both: out, flickering or dim, from
  the start or during the flight. The network is not told that. The Play tab's drone keeps good ones
- With less than 60 lux on the ground the drone's idea of its sideways speed gets worse the darker it
  is. With no light at all it only feels itself speed up, and drifts. The 3D sensors and the laser bring their own light
- How bright rooms are: from about 450 lux on an overcast day and 30 to 90 under lamps to 1 lux by a street
  light and 0.05 by the moon

Seen from outside, in the preview and Play, a dark room shows as eyes used to the dark would see it: only faint
shapes, until the drone's lights are on. How faint is chosen by eye.
Each light's shadows are real in training only as far as its own camera can tell: the light sits so close to it
that it sees almost none. In the nice view the first drone's lights cast shadows; elsewhere a light ends
behind the first thing it meets.

Sources: [the LED](https://www.digikey.com/en/products/detail/cree-led/XQEAWT-H2-0000-00000BEE5/5423121) and
[its datasheet](https://downloads.cree-led.com/files/ds/x/XLamp-XQE.pdf), the lens's
[drawing](https://www.carclo-optics.com/sites/default/files/images/optics/10414-REV-1B-05-12-11.pdf),
[figures](https://www.carclo-optics.com/optic-10414-led-lumileds-luxeon-c-lime) and
[weight](https://www.luxeonstar.com/carclo-39.2-degree-10mm-frosted-optic),
[motion sensor datasheet](https://edit.wpgdadawant.com/uploads/news_file/program/2021/36691/tech_files/PMW3901MB-TXQT-DS.pdf)

## What behaves like the real thing

All in `drone_nn/hardware.py`, with the source of every figure:

- Motors take about 0.09 s to change speed, and lose power as the battery empties. Each
  flight has slightly different motors
- Orders reach the motors 8 ms late: gyroscope filters, the network's own computing time on
  the drone's processor, and the control loop
- Propellers twist the drone when they change speed, and resist being tipped over
- The battery drains and its voltage drops under load. Flights start at 15 to 100% charge
- Drag as measured in flight; propellers lift more close to the ground or a box
- The downward laser is a 27 degree cone that reports the nearest thing, with error, 40 times a
  second
- The 3D sensors see less far on dark or slanted surfaces, thin things, in the corners of the
  picture and in daylight, with the datasheet's errors. Every flight has other surfaces and
  other light. A zone that gets too little light back sees nothing
- The 3D sensors drain the battery too: 1.9 W together
- The network gets an estimated speed, position, height and tilt. The errors are what a real
  Crazyflie with this Flow deck showed against motion capture: 0.075 m/s, 2 cm in height,
  1.6 degrees. Sideways it slowly loses track of its position until the next target is given.
  Only rewards and crash checks use the exact values
- Crashes use the vendor's 32-part shape, a disc per propeller and a box per board
- The boards sit where the datasheet drawings put them, lengthways and sideways

Our own estimates: how much light the camera's lens lets through, the voltage of a full pixel, how quickly its
exposure follows and its stripes, the lights' mass, places, lens and driver, when they come on and go off and how they fail, how the light in rooms changes, how the
speed error grows in the dark, board heights (to a millimetre or two), where the laser sits on the
Flow deck, the 3D sensor boards and their mass, how much infrared things in a room reflect, how much motors differ, and how fast the height and tilt errors wander.

Vibration: only its effect on the gyroscope, at the noise level Bitcraze's own filter assumes
(0.1 rad/s). We found no unfiltered in-flight recording to check it against.

Not simulated: motors shaking the camera, light bouncing around a room (it is an even glow), the downward laser struggling in sunlight or on dark surfaces, the 3D sensors
getting stray light from each other, mirrors or glass, the Flow deck losing speed over plain or
shiny floors, and air pushed around by nearby objects.

Sources: [firmware](https://github.com/bitcraze/crazyflie-firmware),
[thrust upgrade kit](https://www.bitcraze.io/2022/10/thrust-upgrade-kit-for-the-crazyflie-2-1/),
[kit measured in flight](https://github.com/learnsyslab/drone-models),
[position error](https://arxiv.org/abs/2501.03416),
[network time on the drone](https://arxiv.org/abs/2512.14450),
[ground effect](https://github.com/utiasDSL/gym-pybullet-drones)

## The distance sensors

Six ST VL53L5CX 3D sensors, one on every side: front, back, left, right, up, down.

- Each gives a picture of 8 x 8 distances, 15 times a second, 45 degrees wide and high
- Range in the dark: typically 3.5 m on white, 1.3 m on dark grey. In bright light 1.1 and 0.8 m
- Four times 45 degrees is half the way around: what is between two sides is not seen
- Five sit on a board of our own on top, in place of Bitcraze's Multi-ranger; the sixth on a
  small one under the AI-deck, in front of the Flow deck. These boards do not exist yet: a real
  drone needs them made

One VL53L1x laser on the Flow deck v2, looking down, up to 2.9 m: height, 40 times a second.
The Flow deck (28 x 21 x 4 mm, 1.6 g) also measures speed, see the estimates above.

Sources: [VL53L5CX](https://www.st.com/en/imaging-and-photonics-solutions/vl53l5cx.html),
[its datasheet](https://cdn.sparkfun.com/assets/6/e/3/0/6/vl53l5cx-datasheet.pdf),
[the same sensor flown on a Crazyflie](https://arxiv.org/abs/2208.12624),
[Flow deck datasheet](https://www.bitcraze.io/documentation/hardware/flow_deck_2/flow_deck_2-datasheet.pdf),
[deck compatibility](https://www.bitcraze.io/documentation/system/platform/cf2-expansiondecks/)

On open ground, `obstacles` in `drone_nn/config.py` puts up to 12 random pillars and boxes around each
drone, in new places every flight. Hitting one is a crash.

## What the network sees and does

Input: the camera's picture, 80 x 80, and 411 numbers in the drone's own frame:

| Index | Meaning |
|---|---|
| 0-2 | offset to the target (m, at most 2) |
| 3-5 | which way is up |
| 6-8 | velocity (m/s, divided by 2) |
| 9-11 | rotation speed (rad/s, divided by 5) |
| 12 | height above the ground (m, divided by 2, at most 1) |
| 13-16 | its previous output |
| 17-20 | how fast each motor should be turning by now (1 = full speed) |
| 21 | battery voltage ((V - 3.7) / 0.5) |
| 22-24 | offset to the next spot (m, at most 2); the target again when none comes after |
| 25 | downward laser closeness (0 = nothing within 2.9 m, 1 = touching) |
| 26 | 1 when its own lights are switched on, 0 when not; not whether they work |
| 27-410 | the 3D sensors front, back, left, right, up, down: 64 closenesses each, row by row from the top left (0 = sees nothing, 1 = touching, falling to 0 at 4 m) |

Each 3D sensor's 64 numbers are boiled down to 16 first; the four around the drone share how.
The picture goes through three image layers and comes out as 64 numbers. With the other 27 that
makes 187, which go into a layer of 128. A memory of 64 numbers (an LSTM) reads that layer, and the
second layer of 128 reads both. The memory is kept for a whole flight, over all its targets, and is
blank at the start of the next. Learning goes over stretches of at most 64 decisions in a row.
194,372 weights fly the drone. A network saved before it was told that its lights are on, or the next spot, still
works: the new inputs do nothing until it learns to use them, and training first keeps a backup of it.

Output, 4 numbers from -1 to 1, one per motor: -1 is off, 0 is hover thrust, 1 is full.

A target counts as reached after staying inside the reach radius for the hold time. Then a new one
appears, or in stages 1 to 3 it stays. A flight ends on a crash, a landing, tipping past 90 degrees, flying
far away, or at the time limit. "Best" is the most targets per flight over 100 flights, then
the fewest crashes.
