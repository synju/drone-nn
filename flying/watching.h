/* The trainer's preview in a room that the engine draws: drones that something else flies, engine_view.h and this on top.
 * And their sound, which needs no room. Every function may be called from any thread and returns at once, but the two that end. */
#pragma once

#include "embed/engine_view.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct watching watching;
/* drone: as for flying_start. */
ENGINE_VIEW watching* watching_start(engine_told told, const char* drone);
ENGINE_VIEW void watching_end(watching* it);
/* For all functions of engine_view.h but its start and end. */
ENGINE_VIEW engine_view* watching_view(watching* it);
/* Where everything is now, see state() in ../preview/worker.py: `many` numbers. */
ENGINE_VIEW void watching_now(watching* it, const float* now, int many);
/* The points of the first drone's 3D map, three numbers each, in the room, m. They stay until the next ones. */
ENGINE_VIEW void watching_points(watching* it, const float* points, int many, float cell);
/* The colour of one of its parts, as light, in the order of PARTS in the drone's file in ../drone_nn/drones/; NULL: its own. */
ENGINE_VIEW void watching_dye(watching* it, int part, const float* colour);
/* The head they all wear: a .glb file and a simpler one of the same for further off. "" for none. */
ENGINE_VIEW void watching_wear(watching* it, const char* head, const char* simple);

typedef struct hearing hearing;
/* NULL if there is nothing to hear with. */
ENGINE_VIEW hearing* hearing_start(const char* drone);
ENGINE_VIEW void hearing_end(hearing* it);
/* For each of `many` drones 13 numbers: which one, how loud from here, where its motors are (-1 left to 1 right, four), their
 * speeds in turns a minute (four), its speed, how fast it scrapes and how hard it hit something since the last time, all m/s.
 * hum: how much of the propellers to hear, 0 to 1. */
ENGINE_VIEW void hearing_now(hearing* it, const float* drones, int many, float hum);
ENGINE_VIEW void hearing_quiet(hearing* it);

#ifdef __cplusplus
}
#endif
