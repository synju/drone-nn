# Outside: first spec

What was agreed, and what is built by now. The environments themselves are in
[environment-ideas.md](environment-ideas.md), their parts in [environment-parts.md](environment-parts.md).

## The idea

- Inside and outside are one place: the drone flies out through an open door or window and back in.
- The messy workshop comes first. It stands on its own plot.
- Every plot is random, like the rooms: its shape, edges, ground, garden and what stands on it.
- Settled: one closed plot, from about 15 x 15 to 30 x 30 m, closed off on all sides. The more stands on it, the bigger.
  Approved examples: [docs/plot-plans.png](docs/plot-plans.png). The photo that is now behind the windows
  carries on beyond it. A street can come later.

## Where it lives

- All of it goes in the shared library, `~/Projects/asset-library`, so other projects can use it: models, textures, plants,
  roofs, fences, and the rules that make plots and gardens.
- Nothing in there depends on drone-nn. drone-nn only holds the flying: wind, sensors, crashes, and knocking things in Play.
- Each model works on its own: its own origin, real size in metres, swappable textures.

## More rooms in the workshop first

These change the shape of the building, so they come before its outer walls and roof.

1. **Kitchen:** counter with cupboards, sink and tap, fridge, kettle, microwave, small table, chairs, plates and cups, dishcloth
2. **Bathroom:** toilet, basin with tap, mirror, toilet roll, towel, soap, wall tiles, mop and bucket, sometimes a shower
3. **Office:** a proper desk, office chair, computer, papers, whiteboard, next to what it has now

- Not every workshop has all of them. A small one may only have a bathroom, or a kitchen counter in a corner of the main room.
- New layouts with three to five rooms.
- The bathroom is tiny, about 1.2 x 2 m, with a real door and a small high window or a vent. The kitchen is a bit bigger.
- Kitchen and office have a door or an open doorway. All doors stand at a random angle.
- Kitchen and bathroom share a wall where possible: the pipes run there.
- A mirror can fool laser sensors. Needs real figures.

## What has to be made

1. **Ways out:** doors that stand open, a roll-up workshop door, windows that open
2. **Building outside:** outer walls, window and door frames, corners, a step at the door
3. **Roofing:** flat, sloped and corrugated roofs, gutters, drainpipes, chimney, vents, skylights
4. **Ground:** concrete, gravel, grass, dirt, paving, puddles, kerbs, small slopes
5. **Vegetation:** grass, weeds, bushes, hedges, climbers, trees, fallen leaves
6. **Edges of the plot:** see below
7. **Yard things:** pallets, drums, skip, water tank, wheelbarrow, scrap, a parked car or trailer
8. **Overhead:** power lines, poles, washing line, outside lamps, awning
9. **Sky and weather:** sun, clouds, dusk, night, later rain and fog

## Consistent heights and windows

- Rooms have one of two heights: 2.7 or 3.2 m.
- All windows of a building have their tops on one line, whatever their size, and are spaced evenly. One main kind, one narrower, and a small one for the bathroom.
- The edges of a plot have one full and one low height, and at most three kinds. A neighbour's building may be higher.

## Edges of the plot

1. **Wooden fences:** upright planks, horizontal slats, pickets, old ones with gaps and missing boards
2. **Brick walls:** bare, painted, plastered, low or high, some with a coping on top
3. **Concrete:** block walls, precast panels between posts
4. **Metal:** corrugated sheets, steel palisade, railings
5. **Wire:** chain-link mesh, barbed or razor wire along the top
6. **Stone:** dry-stacked or mortared
7. **Green:** hedges, or a fence overgrown with climbers
8. **Other buildings:** the neighbour's wall or the back of a shed as one side

- Each side can be a different kind, and a side can change halfway.
- Kinds can be combined, like a low brick wall with a wooden fence on top.
- Random: height, colour, wear, leaning posts, gaps.
- Gates match what they are set in: wooden, steel bars, sheet metal, sliding.

## Shed, garage and driveway

Some plots have them, others not, in any mix.

1. **Garden shed:** wood, metal or plastic, about 2 x 2 to 3 x 4 m, own small roof. Mower, spade, rake, hose, pots, bags of soil,
   shelves. Door at a random angle, so the drone can fly in.
2. **Garage:** attached to the building or on its own, one or two cars wide. Roll-up, tilting or double doors, closed, half open or
   open. A car or none, shelves, tyres, bicycle, boxes. When attached, sometimes a door to the inside.
3. **Driveway:** concrete, paving, gravel, asphalt or two wheel tracks with grass between. Oil stains, cracks, weeds.

- A driveway runs from the gate to the garage, or to the roll-up door of the workshop when there is no garage.
- A garage always has a driveway. A driveway can be there without a garage.
- Nothing blocks the driveway but a parked car.
- The shed stands in a corner or along an edge, with a path to it when there is a garden.
- A garage is always 2.7 m high, the lower of the two wall heights. It is only attached to a building with 3.2 m walls.
- Built: garage, shed, trailer, and 12 kinds of cars modelled by hand plus wrecks, in the colours of real roads, some dusty or muddy, some with windows down.
- The shed's path is there too. Still to do: the door from an attached garage to the inside.

## Garden or not

How much of the plot is garden:

1. **None:** concrete, gravel or dirt with yard things, weeds only in cracks and along walls
2. **A bit of both:** a paved or gravel yard with a strip of lawn, a bed along the wall, pots by the door or one tree
3. **Mostly garden:** lawn, beds, bushes and trees, a path to the door, maybe a patio or shed

How well it is kept:

1. **Neat:** mown lawn, trimmed hedges, clean edges
2. **Lived-in:** longer grass, some weeds, a hose and a few tools lying about
3. **Overgrown:** tall grass, wild bushes, climbers over the edges and the building

Both are settings of the environment now: garden and upkeep.

The kind of place steers the odds. A workshop is more often a bare yard or a bit of both, a house more often has a real garden.

## Where things go

- Paths lead somewhere: from the gate to the door, to the shed.
- Beds follow the walls and edges of the plot.
- Trees keep some distance from the building.
- Pots stand by doors.
- Weeds grow where nobody walks.
- The way from the gate to the door stays open.
- A few things break the rules on purpose, more of them in a messy place.

## Light

- Built: outside is as bright as real daylight beside the rooms. Whoever watches gets used to it going in or out; a drone's camera sees the real difference.
- Outside lamps are lit at dusk and at night, except by moonlight and street light.
- Built: nothing is baked any more. A room's light takes seconds, and any time of day can be chosen in the room there is: it fades over. It does not run by itself.
- Built: things outside shade the ground around them, also without sun; a cloudy day has a weak sun behind the clouds with soft shadows. Shiny things reflect the place they are in themselves.
- Built: no lamp leaks light through its shade or base, and every light source on a thing is a lamp of its own. Rules: CLAUDE.md.
- Built: a picture only draws what is in view, of other rooms only what shows through doors and windows, and simpler copies of what is far away.
- Built, only in Play: clouds, rain with wet ground and puddles, fog in the distance and fog banks. Worked out while drawing, none of it inside the rooms.
- Sun that falls in through a window is still weaker than real sun.

## What changes for flying

Built: lasers, camera and crashes work on the real shapes outside, and flights use the whole plot.

- About a quarter of the flights start close to an open door or window, on either side. Of the others four in ten start in the yard.
- Targets go wherever there is a free way. Close to an open door or window, half of them are on its other side: in or out
  of the building, the garage or the shed.
- The camera of the preview goes along when its one drone starts a flight on the other side of the building's walls.

Still to come:

1. **Wind:** stage 5 has it, but the same everywhere. It should be calm indoors, stronger outside, gusty round corners
   and weaker behind solid walls.
2. **Lasers in sunlight:** real ones see less far in bright sun. Not simulated yet. Needs real figures from the makers.
3. **Camera:** it has to adjust when going from a dark room into bright sun.
4. **Thin things:** twigs, wires and mesh are hard for the lasers to see.
5. **See-through edges:** mesh, railings and gaps let the camera and part of the laser light through. Solid walls block both.
6. **Soft things:** leaves and grass need their own rule for what counts as a crash.

## Doors and loose things

Built. The idea: high performance, and it still looks decent.

- **Doors** (outside door, cabinets, gates) stand at a random angle: closed, ajar, half open or wide open. They never move,
  not from the drone and not from wind.
- **Loose things, only in Play:** paper, empty cans, plastic cups and light packaging can be knocked over, and some blown
  away by the propellers. They fall, roll, push each other and stay where they end up. Hanging bulbs and cables swing.
- **Everything else stays put:** bottles, boxes, mugs, tins, toolboxes, crates, furniture. Leaves are not blown about.
- Only what is touched or blown costs anything; what lies still is not worked out.
- **Light on loose things:** cheap and live. They take the light of the spot they are at and get a simple soft shadow that
  moves along. They are left out of the light that is worked out beforehand, so no shadow stays behind.
- **Training has no physics for things.** Touching anything but the floor stays a crash. Doors stand at any angle and
  some cans already lie on their side.

## Order of work

1. Kitchen, bathroom and a better office in the workshop
2. Workshop outside, with a roof and an open door
3. Yard with ground, edges and yard things
4. Wind, sunlight and mirrors on the sensors
5. Vegetation: grass and bushes first, then trees
6. Weather

Plants grow from random rules, so no two are alike. That can later become the plant and tree generator, and the outside
of the workshop the start of the building generator.

## Still open

- What counts as a crash in leaves and grass?
- How much drive space it may take: textures, plants and rooms made for the nice view
