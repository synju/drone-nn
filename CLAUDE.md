# Rules for drone-nn

## Lamps: no lamp may leak light

Light only leaves a lamp where it really could: never through its shade, housing, base plate or the wall behind it.
This holds for every lamp in every environment, at every time of day.

- The models are in the shared library: follow `~/Projects/asset-library/CLAUDE.md` when making or changing one.
- In the engine (`~/Projects/engine/engine/look.cpp` and its `shaders/`), only the glowing surface itself is left out of what blocks a lamp's light.
  Never leave out a box or a distance around the lamp: that cuts holes in shades and base plates.
- Every light source is a lamp of its own, with its light starting where it shines freely. Two sources on one thing never
  share one point in the middle.
- A fault seen on one lamp is looked for on all of them, and fixed at the cause.

## Cars: read cars.md first

`~/Projects/asset-library/cars.md` is a mandatory reference for anything about cars: making one, changing one, or putting them in a plot.
Go through its list of details with close-up pictures before calling a car done, and brief every agent that works on cars to do the same.

## Drawing and performance: read techstack.md first

[techstack.md](techstack.md) is a mandatory read before changing how anything is drawn, or how fast: light, materials, shadows, reflections, weather.
Keep its list up to date, and brief every agent that works on the picture to read it too.

## Moving to C++: read plan.md first

[plan.md](plan.md) is how the drawing, physics and room maker move from JavaScript and Python into our own C++ engine.
Read it before adding anything to how a room is drawn, flown in or made: new features are made in the engine. The JavaScript is gone.
