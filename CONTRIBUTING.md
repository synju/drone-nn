# Getting started

Three repos belong together, and they look for each other in these folders:

| Repo | Folder | What it is |
|---|---|---|
| [drone-nn](https://github.com/synju/drone-nn) | `~/Projects/neural-networks/drone-nn` | the app, the training, the drone |
| [engine](https://github.com/synju/engine) | `~/Projects/engine` | our C++ game engine, the room maker, the 3D model viewer. Knows nothing about drones |
| [asset-library](https://github.com/synju/asset-library) | `~/Projects/asset-library` | models, textures and droids, made with Blender from code |

## Before you start

- Linux with Wayland (made on Arch), and a processor with AVX2
- A graphics card with Vulkan. Training is set to use an NVIDIA card (CUDA)
- About 20 GB of free space
- On Arch, this installs what has to be there:

```bash
sudo pacman -S --needed git git-lfs cmake ninja gcc shaderc python curl zstd sdl3 libpng simdjson libjpeg-turbo wayland wayland-protocols vulkan-headers
```

On another Linux the packages have other names; `./setup` tells what is missing.
Blender (5.3) is only needed to change or add models.

## Set it up

```bash
git clone https://github.com/synju/drone-nn ~/Projects/neural-networks/drone-nn
```

```bash
~/Projects/neural-networks/drone-nn/setup
```

It gets the other two repos, installs the Python packages, builds everything and downloads the packed models.
Then start the app:

```bash
~/Projects/neural-networks/drone-nn/manager
```

Look at a droid:

```bash
~/Projects/engine/build/model_viewer ~/Projects/asset-library/droids/parts/hask
```

## Where a change belongs

- How the drone flies, is trained or controlled, and the app's window: `drone-nn`
- Drawing, light, physics, effects, making rooms, the model viewer: `engine`. Nothing about drones goes in there
- Models, textures, droids: `asset-library`

Read `CLAUDE.md` of the repo first: it has the rules. For drawing also `techstack.md`, for the direction of the engine `plan.md`, for cars
`asset-library/cars.md`.

## Building again after a change

- `engine`: `ninja -C ~/Projects/engine/build`, and for the room maker `ninja -C ~/Projects/engine/maker/build`
- `drone-nn/flying`: `ninja -C ~/Projects/neural-networks/drone-nn/flying/build`, also after a change in the engine
- Models of rooms: pack them again (about 8 minutes, needs Blender), or the app makes rooms with Blender:
  `cd ~/Projects/asset-library && blender -b --factory-startup -P pack.py`.
  The owner then puts the new parts online with `asset-library/share_parts`

## Sending a change

Fork the repo, make a branch, and open a pull request. Say what changed and what you looked at to see that it works; for anything one can see,
add a picture.
