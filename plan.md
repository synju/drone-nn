# Plan: from JavaScript to our own C++ engine

What we find out in drone-nn should be used in games. So the drawing, the physics and the making of worlds move, part by part,
into a real game engine in C++. drone-nn is the first to use it, the games come after.

**It is made for PC now.** Consoles and Android come later, and nothing we build may stand in their way.

Status: written 2026-12-26. Built: steps 1, 2, 4 and 5, so the whole app is drawn by the engine, flying and the trainer's preview included.
Of step 3: simpler models further away, the setting for detail, and the figures. Its other three parts are next.

## Rules

- **The engine knows nothing about drones.** It has its own folder, next to the asset library. drone-nn only uses it.
- **Piece by piece.** One piece is converted, put to use in drone-nn, and only then comes the next. Never everything at once.
- **What works now keeps working.** A piece is replaced only once the new one is as good. Then the old one goes.
- **New features are made in C++ only.** The JavaScript only gets repairs.
- **Worlds are made while the game runs**, new ones every time. The same number gives the same world.
- **Never wait for a whole world.** You are in it at once, and the rest is made and loaded while you look and fly, see below.
- **It has to be fast.** That is planned from the start, not added at the end.
- **You decide when a step is good enough**, by looking at it.

## What it is built with

| Part | Choice | Why |
|---|---|---|
| Language | C++, built with CMake | What games are made in, and the libraries below are C++ too |
| Window, controller, sound | [SDL3](https://github.com/libsdl-org/SDL) | The same code on Linux and Windows, and elsewhere later |
| Talking to the graphics card | SDL3's own GPU part | Uses Vulkan on Linux and Windows, and can use DirectX 12 on Windows |
| Physics | [Jolt](https://github.com/jrouwe/JoltPhysics) | Used in Horizon Forbidden West and Death Stranding 2 |
| Effects | [Effekseer](https://github.com/effekseer/Effekseer) | Has its own editor for making effects |
| Finding the way | [Recast Navigation](https://github.com/recastnavigation/recastnavigation) | Used by Unity, Unreal and Godot |
| Models | Our asset library, made in Blender | Stays as it is |

## Keeping the door open

We don't build or tune for consoles or Android now. These habits are what makes adding them later possible:

- Everything that differs per platform (window, files, controller, sound, graphics card) sits behind one thin layer. The rest of
  the engine never calls the system or SDL3 directly.
- The engine needs no Python, no Blender and no web page to run.
- How much detail, how sharp and how far is a setting, not fixed in the code.
- Only libraries that can go there: SDL3 and Jolt have versions for consoles and Android, Effekseer has console versions, Recast is plain C++.
- Memory is counted: each part of the engine can say how much it uses.

## A world comes in while you are in it

- **What goes where is decided first.** That takes milliseconds, so the whole world is known before anything of it is made.
- **Nearest first, and what you look at first.** Walls and floors, then big things, then small ones. What is behind you or in other rooms comes later.
- **Rough first, then fine.** A simple version of a model shows until the full one is there. Textures and soft light get better the same way.
- **In the background.** Making and loading runs on the other processor cores, and only a little goes to the graphics card per frame,
  so the picture never stutters.
- **What is solid is there before you can reach it.** You never fly through a wall that has not come in yet.
- **What is far behind you is let go again**, so a world can be bigger than the memory.
- **The order never changes the world.** The same number gives the same world, whichever way you go first.

Training is the exception: it gets each room whole, because what it can hit may not depend on how fast the computer is.

## The three hard parts

1. **Size.** The room in your recordings is 1.4 GB in its file, plus 156 MB of light, with 13 million triangles. The library is 2.3 GB.
   That is too much for any game. The engine has to keep each model once and place it many times, with simpler versions further away,
   and pressed textures.
2. **Light.** Soft light is now worked out in advance for every spot of a room, in some seconds. In a game that has to be
   much quicker, or worked out while playing. Day to night has to keep working.
3. **Effekseer in our picture.** It has its own code for each graphics system, and none that we know of for SDL3's. Written 2026-12-27: `engine/effects.cpp`.

## Steps

### 1. A room in a C++ window

- The engine's folder, with a window, a camera and a controller
- It loads a room we already have bit by bit, nearest first, and draws it plainly: shapes, textures, colours
- You see: one of your rooms in a new window, next to today's

### 2. The look

- The shaders move over, a group at a time: materials, sun and lamps, shadows, dark corners, reflections, glass, glow and final colours
- Then grass, rain, fog and clouds
- From here `techstack.md` is about the engine
- One group is finished and looked at before the next one starts
- You see: the same room looking like it does today, day and night
- In use: looking around a room in the app is drawn by the engine. Flying still uses the old view

### 3. Small and fast

- Each model kept once and placed many times. Done 2026-12-27 for what stands in the garden; things inside a building keep their own shape, as their flat sides are cut to suit the window shadows
- Simpler versions of models, pressed textures, and a setting for how much detail there is
- A cheaper way for the soft light, which starts rough and gets better while you look. Done 2026-12-27: a large workshop can be entered after 8 seconds, its real light is there after 24
- You see: the same room, with how much memory it takes and how long a frame takes, next to today's

### 4. Physics

- Jolt for collisions and for what gets knocked over
- The drone's flying in C++, with the figures we have now: motors, air drag, lift. That is drone-nn's own code, not the engine's
- Flying first, then collisions, then knocked things
- You see: flying in the new window, knocking over cans
- In use: flying in the Play tab, with everything it has now: drone camera, lights, sounds, dials

### 5. The preview

- The trainer's preview is the last thing still on the old view: many drones, heads, colours, target
- In use: the preview is drawn by the engine too. Nothing needs the JavaScript any more, so it goes
- You see: the app as it is now, without a web page in it

### 6. The room maker

- `plan.py` and what it uses move to C++: layouts, plots, gardens, sheds, doors, what goes where, colours and wear
- Then what `live.py` does with Blender: building walls, floors, roofs, and putting the room together, a bit at a time and nearest first
- Blender only makes the models, on your PC
- One part at a time: Python keeps doing the rest and calls the C++ for what is done
- Training uses the same room maker
- Done 2026-12-27. Shapes are made in one go, as they take 1.5 seconds; it is the light that comes nearest first
- You see: a new room at the press of a button, without Blender, and you are in it straight away

### 7. Effects

- Effekseer in the engine: fire, smoke, sparks, dust. Done 2026-12-27
- You see: a fire that glows and lights the room

### 8. Characters

- Recast works out where one can walk in a room that was just made
- You see: something walking through a new room, round the furniture

## What stays as it is

- Training, with MuJoCo and PyTorch. Only its rooms come from the new room maker in step 6
- The app's own windows and tabs
- Blender and the asset library, for making models

## Still open

- The engine's name. Until you have one, its folder is `~/Projects/engine`
