# Tech stack: how the picture is made

Read this before you change how anything is drawn: light, materials, shadows, reflections, weather or performance.
Keep it up to date: when a technique is added, changed or dropped, change its row here.

Our own engine, `~/Projects/engine`, draws the picture in the Play tab and in the preview's nice view. The web page it
replaced is gone since 2026-12-27: a `.js` file named below is where something came from. Training draws with `drone_nn/room_view.py`, which is simpler.

## Rules

- Speed counts as much as looks: every technique has to earn its cost.
- Nothing is baked that would keep a room from going from day to night.
- Prefer what is worked out while drawing, and only where it is seen.

## The list

| # | Technique | Now | Where, and what is missing |
|---|---|---|---|
| 1 | Procedural noise | In | `noise`, `cloud` in `shaders.js`: dirt, wear, clouds, fog banks, puddles |
| 2 | Normal mapping | In | Scanned materials, and small bumps from noise |
| 3 | Roughness maps | In | Scanned materials; wet ground gets smoother. Things of one colour get theirs from noise, with small bumps: fine lines on metal (`brushed`), a grain on plastic and rubber, scratches (`scratched`), fading and dirt round chips on paint. In the `PLAIN` and `PAINT` parts of the surface shader, by how rough and how metal it is. Bumps fade with distance (`close_`). On both, not on cars or what moves: dust on top, dirt near the ground, rubbed edges. Scanned floors and walls get more nearer than their picture is sharp (`nearer`, `nearest`): grit, or on wood fibres along its grain (`FIBRES` in `live.py`, passed as `grain`: 1 across, 2 up) |
| 4 | Ambient occlusion | In | `CREASES`, from the depth picture. In the engine at half size |
| 5 | Soft directional shadows | In | The sun: sharp where things touch, softer further away. A shadow edge narrower than a few dots of the sun's picture is smoothed over 4 x 4 dots, or it shows as steps (`sunlight`). The engine has a second, finer sun picture of the 4 m round the eye (`sunClose`), the page does not |
| 6 | Subsurface scattering | Partly | Sun shines through leaves and petals. Not in wax, skin, cloth or lampshades |
| 7 | Planar reflection | Partly | In the engine flat glass: `Look::mirror`. Puddles and smooth floors mirror the drone only in the page: `mirrorDrone` in `play.js`. All else shiny reflects a picture of the room it is in (`mirrored`) |
| 8 | Water caustics | No | There is no open water yet, only puddles |
| 9 | Fresnel rim lighting | Partly | Real Fresnel on all surfaces (`edgeOn`). No extra glowing rim: that is an effect, not how things really look |
| 10 | Volumetric fog | In | `weather.js`: distance fog, fog banks, glow round lamps. Only in Play |
| 11 | Emissive bloom | In | `FINISH`: lamps and screens glow. No fire yet |
| 12 | ACES filmic tone mapping | Another one | AgX (`agx` in `shaders.js`) does that job. The two should not be used together |

The list comes from a game dev power pack on augmentclaude.com. We have not used the pack itself.

## Night and eyes

- From a dark room at night, the yard is never much brighter than once you are in it: `GLIMPSE` in `roomlight.js` and `daylight.cpp`
- By day the yard is at most 3 times brighter or darker than the rooms (`BEYOND`), and eyes in a shed or garage get used to no less than a fifth of the yard's light (`yard / 5`). Without it the yard glares from a dark shed
- So that a shed is not black then, the light stored on things in it is raised, the darker the more (the loop over `roomMany` in `surface.vert` and `shaders.js`). It goes by the light and not by the place, so no line shows at the door. A choice of looks
- Metal's reflection gets darker where something keeps the window light away (`shut_`): a sink had no shadows without it
- A drone's lights make the room round it a little brighter for the eye, never the world outside: `lift` in `roomlight.js`

## Things thinner than a pixel

- What a blade, leaf or petal is told per point is read `centroid` or clamped (`vGrass`, `up_`, `vOut`, `vEdge`): read beyond its edge, a colour goes below nothing, and packed for smooth edges (`seen`) that comes out as a white dot. In `shaders.js`, `surface.frag` and `lawn.vert`
- Smooth edges are averaged as they will be seen (`squeeze`). In a flash, that goes far down for the drone's camera (`view.js`), or thin wires flicker. Never plain light all the time: then glints on spikes and wires twinkle. The engine has no drone's camera yet: do the same there when it gets one

## The same in the engine

Everything marked In or Partly is there too, in `engine/shaders/` and `engine/look.cpp`. Names that differ:

- The drone is no part of a room: `flying/craft.cpp` reads the chosen one's shapes and pictures from `assets/looks/<drone>/`, made by `blender/look_of.py`, and its figures from the app (`flying/kind.cpp`). The drone that is still in a room's files is left out
- Surfaces: `surface.frag`, built once for each kind (`SURFACES` in `CMakeLists.txt`)
- Order of drawing: `Look::draw`. Sun, then lamps, then reflections, a little of each per frame
- Numbers for time of day, weather and eyes: `daylight.cpp`
- Weather: `mist.frag` for fog and rain, `outside.frag` for clouds
- Rain has six strengths, light drizzle to insane rain: one number, `rain` in `AIRS` (`weather.js`, `daylight.cpp`), sets how many streaks there are, their length and width and how fast they fall. Keep them short and faint: long or solid streaks look like a monsoon seen too close. The same number raises the water (`full` in the surface shader): the harder it rains, the more of the ground is puddle
- Rain slants with a wind that turns, dies down and gusts (`slant`), the same in both views. Only the streaks do: wet ground and shelter are still worked out as if it fell straight down
- Rain stays out by `ground.bin`: beside how open the ground is, it holds how high the highest thing over each spot is (`cover` in `coarse.c`, leaves left out). `rainTop` reads it for falling rain, wetness, puddles and splashes. A room saved before that uses its room boxes as roofs
- Shadows in the grey light of a window are stored as a picture, `shade.bin` (`panes.py` lays it out, `shade` in `glow.c` fills it): one dot per 7 to 22 mm on every flat thing in a room, 50 on ceilings, how much of the window light gets there. `light.bin` holds that light as if nothing stood in the way (`vPane`), and the shader multiplies the two (`shadeMap`). Window bars are not in it: they only show in the sun's own shadow. Curved things keep their light per point. A room saved before that has no such picture and still works
- The stored light is worked out on the processor (`asset-library/fast/glow.c`): a ray looks at eight boxes or eight triangles in one go, and `shade.bin` is worked out at every fourth dot first, each dot only where those differ. Small loose things (`alone`) look as well as large ones, or a switch is darker than its buttons
- In a new room the light is what takes the time, not the shapes. It is made in steps (`Light::Step` in `engine/maker/light.h`, `glow_looks` in `glow.c`): a rough light where one starts and a hint of it elsewhere, then the real light there, then everywhere. After each step the light files are replaced and the engine fades to them; the shapes stay. In the end it is the same light as when made in one go
- Whole rooms are made by `engine/maker`, without Blender: about 20 s for a large workshop and 2.5 GB of memory, it was 83 s and 8.7 GB. The app gives it half of the processor, after everything else (`gui/room_maker.py`)
- Points that touch share their light (`touching` in `engine/maker/refine.cpp`), or a wall made of two pieces has a line where they meet
- Daylight gets less towards the ceiling on purpose (`higher` in the surface shader, down to 0.45): more than the stored light says. That is a choice of looks, not worked out
- Drops and running water: `watered` in the surface shader, on glass, metal, leaves and smooth things, as much as `rainOn` (or `rainAt` for a window) says. Never on the ground, it sparkles there. Each drop lands, grows, goes and lands elsewhere by its own clock (`dripped`), which runs faster in harder rain. They fade by distance from the eye, never by dots of the picture: that made them come and go when moving
- Grass and leaves shine far less than their scan says (`calm`): thousands of blades that each mirror the sun add up to a white patch
- Nothing in view gets simpler within 1.5 times the size of the property (`Fineness::whole` in the engine; 0.75 at Medium, 0 at Low), however small it looks, and blades of grass grow as far. Shadows and reflections still go by how small it looks. It costs about 3 to 4 ms in the heaviest views at full screen (2560x1600), mostly the grass
- At most 1920x1200 dots are drawn (`Detail::dots`), always the same whether one moves or not. For a larger window the graphics card makes the picture larger at the very end (`larger.frag`, sharper than plain blending). With that the heaviest views in the yard of 885826 run at 64 to 81 FPS at full screen; at 2560x1600 they were 51 to 59
- Measure FPS while turning a little: a still view is only drawn while things load, which costs extra. And never during a build
- The engine never lowers its size while moving. It used to draw smaller while moving: one sees that at once, and it won little time. What did win time: fewer looks for the shadow of a lamp that gives little of the light (`faint` in `bulbShade`), and only the blades of grass that can be there (`lawn.cpp`)
- A shader for glass, leaves or cars is the same text with other parts switched on: a name declared inside one `#ifdef` and used outside it breaks only some of them, and those things are simply gone in the page. After an edit, ask each program for its `LINK_STATUS`
- Lightning dazzles apart from what eyes get used to (`dazzle`), so it wears off in half a second
- Flying takes about 6 GB of the graphics card's 8: never record next to the running app. If the card drops the page (`webglcontextlost`), the app opens it again once
- A long lamp is a line, not a point (`bulbAxis` in `bulbs.js`, `surface.frag`): its light comes from all along it, and what shines in something smooth is the part of it one sees there. Its shadows still start at its middle

### Speed of the engine

Aim: 120 FPS, never below 60, at 2560x1600, at all times of day, inside and out. What won time, the most first:

- A model that is in a room more than once is stored and loaded once, and drawn wherever it stands: `twins` in the engine's `maker/pieces.cpp` finds them, `placed.bin` says where they stand and which light is theirs, `placed.glsl` puts them there. Only for things in one zone without window shadows of their own, so mostly fences, hedges, flowers and trees. Garden-heavy room 11: `room.bin` 1009 to 375 MB, card memory 2024 to 1738 MB, about the same speed
- Read whole numbers from `room.json` as whole numbers, never through a `float`: from 16.8 million on it is the wrong corner. That mangled the drone in large rooms
- Shadows are worked out once for each dot before anything is coloured (`shadows.frag`): the sun and up to 15 lamps, each with a slot of its own, in `known`. First at half size, then at full size only where dots next to each other disagree. `calm.frag` evens them out
- Colouring then only reads them. Programs built `LEAN` do not even have the code to work out shadows: code that is there but never runs still slows a program down. Reflections, and a view with more lamps than slots, use the full ones
- Blades of grass read the shadow where the sun's ray through them meets the ground, so a shadow breaks up between them. Read right behind them it is a ruler-straight line painted over the grass
- No lists read by a number that is worked out in a shader: the graphics card keeps those in slow memory
- Other rooms, and the yard from inside, are drawn only as far as they show through the holes in the walls (`seenFrom` in `room.cpp`). Not for reflections, whose eye may be in a wall
- The dark corners are worked out at half size. Leaves and other tiny faces get few looks (`tiny`), and so do reflections: they made it stutter for seconds after each change of the time of day
- A lamp gets the cheap hard shadow only if it gives less than 3 % of the light there. At 10 % the border where that starts shows as a step
- The finished picture has blue first (`Dots::Window`), and the app draws it unscaled (`paintEvent` in `gui/room_view.py`), so Qt only copies it. With red first, Qt converted 4 million dots one by one: 23 ms instead of 0.6, and over 100 when the laptop is too hot and holds its processor at 800 MHz. That was 10 FPS
- The processor counts too: hot, it runs at a fifth of its speed. What is done for each picture has to be small there as well
- Pictures wider than 256 dots are pressed in blocks (`press.cpp`: BC7, BC5, BC4), on the threads that load them. Half a gigabyte less in a workshop
- `Around` (light on the drone and loose things) reads the stored light as if it were memory (`File::open`), not with a call for each number
- The app gets a picture while the next is already being drawn (`ask` and `answer` in `platform.h`)

The scanner's 3D points (`cloud.cpp` and `points.vert` in the engine, `scan.cpp` in `flying/`): they are kept in a texture and one draw call makes six corners for each, so
262,144 cost one call. Only the layers of the texture that changed are sent. Their rays, about 1,700 a picture, are worked out in a thread beside
the drawing: the solid world may not change until `wait`. Over the camera's picture a first pass draws a cube for each into depth only, so near points hide far ones.

The network's own cameras (`drone_nn/eyes.py`) leave out what a camera can't see and draw near things first. With the nice view on and all drones shown,
the preview's five flying processes take turns on the graphics card (`_take_turns` in `preview/flyer.py`), so the picture stays quick and the drones fly in slow motion.

To measure: the graphics card slows down when hot (from about 80 °C), and a video as wallpaper takes a share of it too. So compare two ways of drawing in turns within one run, never one run with another.

On purpose not the same:

- Lamps outside are left out of the yard's reflection: it is one picture for all sides of a building
- What a moving thing mirrors is mixed from the two places it sees most of, by how much of each it sees in 96 directions (`Around::place`), so nothing jumps at a door, garage or window. Picking the place it is in showed as a jump within a centimetre
- A reflection is drawn in all light at once, and drawn anew when the light changes. The page draws day and lamps apart and mixes them

Watch out for:

- SDL 3.4 with Vulkan resolves a smooth-edged picture only into the first layer. Resolve into a flat one, then copy (`Frame::copy`)
- Inside a branch that not every dot takes, `dFdx`, `bent` and a plain `texture` or `noise` go wrong at its border: bright dots. Work the height out inside, bend outside, and look noise up with `fineNoise`. Bend from `flat_`, not from a slope out of a normal map, or steep edges glitter
- The FPS number on the page only counts while something moves: standing still it shows an old value
- A bump that stops at once gives rows of bright dots where it stops. Fade its height (`close_` inside `bent`), not only its strength
- The sun's soft shadows look around in another way at every dot. On something round that shows as grain, so four dots next to each other share it (`sunShared`), but only where it was `scattered`: else straight edges get steps
- Cut-to-size things (walls, awnings) get their materials in Blender, from `looks.py`, not from `sketch.dress`. `looks.py` and `lines.py` count for the stamp: changing them saves all items again. The colours of awnings are in `shell_of` in `live.py`
- Indoors and outdoors have their own brightness, and `outdoors` in `live.py` says for each point which one. Across a flat piece that line shows as teeth, so doors to outside and the sides of their opening have a state of their own (`doorways`): from the room's light to the yard's across the wall, by where a point is and which way it faces (`outward` in `surface.vert` and `shaders.js`). Never by which side one looks from: then a door changes in one step
- A room is not always a full box: the notch of an L is outside. `room.json` lists those places as `voids` (`voidsIn` in `maker/build.cpp`, `live.py`). Whatever asks whether a place is indoors must go through `StoredRoom::isIn`, `inVoid` or `Daylight::zoneAt`, or `inVoid` in the shaders, never the box alone. When it did not, fences and trees vanished from the notch as one turned, since only what shows through the doors and windows was drawn.
- Flat glass mirrors what is there now (planar reflection): `Room::panes` finds the flat glass while a room loads, `Look::mirror` picks the pane that fills most of the picture (within 7 m) and draws the scene again from behind it, at half size and only as far as the pane goes, with what moves in it. A depth plane at the glass leaves out what is behind it. Another pane takes over by fading, in a quarter of a second. All other glass, and rough glass, uses the cube pictures of `Look::reflect`. A slightly curved window, as in a car, is one pane as a whole (`bent` in `room.cpp`), with its neighbour in the same line. Parts of a window that touch are one pane too, as a car is stored in several pieces. Each dot looks up where one even bulge of the whole window sends it (`curved`, `paneSees`), as the small waves in a model's glass stretch the mirror picture into stripes, and past the edge of the mirror picture it fades to the cube picture: reading past that edge smears it into stripes. Lamps carried by drones are not in those, so `beamsHere` in `surface.frag` puts the lamp itself on all glass. Not in it yet: grass blades, other glass, light of the drone's lamps on what is mirrored. Off in the lowest detail. Cost at 2560x1600, midday: 109 to 103 FPS at the worst of three windows.
- **Lights carried along count outside by day too.** Fixed lamps go off by day in the yard, garages and sheds; the drone's own lights do not (`beamOut` in `daylight.cpp`, `beamPart()` in `surface.frag`). In the yard they are as weak beside the sun as they really are. In a garage or shed they get the same lift as the stored light there, never above their full strength, so night stays as it was.
- **A room opens in a rough light and gets its real one while you are in it.** `maker_build` with `rough` writes the room with few looks for the light (`rough` in `glow.c`), says `{"rough": ...}`, works the real light out and replaces only `light.bin`, `shade.bin`, `ground.bin` and `room.json`. The shapes, and where each place's light is kept, are the same in both, so nothing moves. The app then calls `engine_view_relit`: `Room::again` reads the new files beside the old, `Look::fade` and `Daylight::anew` fade to them in about 1.5 s. Until then `room.json` has `"rough": true`, and `usable()` in `shuffler_tab.py` does not take such a room for a finished one. Whatever keeps light of its own must read it again in `Guest::relit`
- **Droids in the engine** (`machine.cpp`, `studio.cpp`, `piece.frag`; seen only in `model_viewer`, not in rooms yet): the paint formulas of `droid_looks.py` run on the graphics card, so nothing is baked into pictures; edges and corners are stored with each corner of the shape. Shadows as soft as the lamp is wide (PCSS). It only draws when something changes.
- **To look at a spot, place the drone there:** `flying_place(x, y, z, heading)` in `flying.h`. Do not fly it there.
- **The middle of a wall between two rooms belongs to neither and is always drawn** (`zonesOf` in `maker/pieces.cpp`, `zones_of` in `detail.py`). It was filed as yard, and the yard is skipped when it is not in view: door sills and frames then had holes.
- three.js r128 needs `internalFormat: "RG8"` for a picture of two values, or it stays black without a word
- Rounding: guard every root and division in a shader. One "not a number" spreads over a whole reflection

## To think about

- Planar reflection draws part of the scene a second time, so it would have to be only for the puddle or mirror in view.
- Caustics only make sense once there is a pool, pond or tank.
- ACES or AgX is a choice of look: ACES has more contrast, AgX keeps bright colours from turning harsh.

## Libraries for the C++ engine

| Library | What it is | Licence | In our web page? | What it could do for us | Now |
|---|---|---|---|---|---|
| [Jolt Physics](https://github.com/jrouwe/JoltPhysics) | Physics and collisions for solid things, also soft things, vehicles and floating in water. C++ | MIT | Yes: [JoltPhysics.js](https://github.com/jrouwe/JoltPhysics.js), WebAssembly, by the same maker | Many things stacking and bumping in Play, cloth. Overlaps with `loose.js` and `touch.js`. MuJoCo stays the physics for training | Not used |
| [Effekseer](https://github.com/effekseer/Effekseer) | An editor for particle effects, and the code to play them in an app | MIT | Yes: [EffekseerForWebGL](https://github.com/effekseer/EffekseerForWebGL), WebAssembly, its README shows it with three.js | Fire, smoke, sparks, dust. Rain and fog are already in `weather.js` | In use in the engine since 2026-12-27: version 1.80.8, `engine/third_party/effekseer`, unchanged. It works out where everything is; `engine/effects.cpp` and `shaders/effect.*` are ours and draw it, before fog and rain. Our effects are made by `asset-library/effects.py`, without its editor: flames from a small simulation of hot gas. What shines in an effect is added up for every picture and lights the room as a lamp (`Look::burn`): with shadows drawn anew each time, and what walls throw back. Two at once at most. Smoke gets the light of its place (`Around::smoke`). Only in the engine: the app plays none. Effects with their own materials, or with particles that live on the graphics card, are refused with the reason |
| [Recast Navigation](https://github.com/recastnavigation/recastnavigation) | Works out where a walker can go in a 3D place, finds paths, moves crowds. C++ | Zlib | No official one found. Made by others: [recast-navigation-js](https://github.com/isaac-mason/recast-navigation-js), WebAssembly, MIT, works with three.js | People or animals walking about. No use yet: nothing walks, and its paths are over floors, not through the air | Not used |

Jolt is in use: collisions and loose things in the engine (`solid.cpp`), the drone and wind in `flying/`. The other two are chosen, but not downloaded yet, see [plan.md](plan.md).

## Reference videos

In `~/Videos/reference/`. What to take from them is still to be added.
