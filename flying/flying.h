/* Flying the drone in a room that the engine draws: engine_view.h, and this on top. Every function may be called from any
 * thread and returns at once, but flying_end, which waits until the drawing has stopped. */
#pragma once

#include "embed/engine_view.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct flying flying;

/* drone: which one, told() in ../drone_nn/drones/__init__.py. */
ENGINE_VIEW flying* flying_start(engine_told told, const char* drone);
ENGINE_VIEW void flying_end(flying* it);
/* For all functions of engine_view.h but its start and end. */
ENGINE_VIEW engine_view* flying_view(flying* it);

/* on: fly the drone, else look around again from where one was. The drone waits where it is. */
ENGINE_VIEW void flying_play(flying* it, int on);
/* Seen through its own camera, or from behind. */
ENGINE_VIEW void flying_inside(flying* it, int on);
/* Show the 3D points its scanner finds, in the room and over what its camera sees. It finds them either way. */
ENGINE_VIEW void flying_points(flying* it, int on);
/* The controls most drones have, or the simple ones. */
ENGINE_VIEW void flying_standard(flying* it, int on);
/* The right stick up lifts the camera, so it looks down. */
ENGINE_VIEW void flying_invert(flying* it, int on);
/* How loud the propellers are, 0 to 100. Bumps stay as loud. */
ENGINE_VIEW void flying_loud(flying* it, int much);
/* How fast it may fly ahead and sideways, m/s, and turn, degrees a second; and how far from it one is, seen from behind, m. */
enum { FLYING_SPEED = 0, FLYING_STRAFE = 1, FLYING_TURNING = 2, FLYING_ZOOM = 3 };
ENGINE_VIEW void flying_dial(flying* it, int which, float value);
/* The controller as it is now: left stick right and down, left trigger, right stick right and down, right trigger, -1 to 1;
 * then the left and right bumper, B, Start, Back (which is for the app), A, and the left and right stick pressed in. NULL: there is none. */
ENGINE_VIEW void flying_pad(flying* it, const float* now);
/* Puts the drone there at once, hanging in the air: in the room, m and radians. Only while it is being flown. */
ENGINE_VIEW void flying_place(flying* it, float x, float y, float z, float heading);
/* The drone on or off. */
ENGINE_VIEW void flying_power(flying* it);

/* at, heading: in the room, m and radians. there: 0 while what is around the drone is still coming in. upright: it can be switched on. */
typedef struct { int there, on, crashed, landed, flown, upright; float charge, volts, zoom; float at[3], heading; } flying_state;
ENGINE_VIEW void flying_now(flying* it, flying_state* now);

#ifdef __cplusplus
}
#endif
