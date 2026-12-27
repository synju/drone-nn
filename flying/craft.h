// What the drone looks like, for everything that shows one: its shapes, its lights and what it darkens.
#pragma once

#include <array>
#include <cmath>

#include "engine/movers.h"
#include "flight.h"

namespace drone {

using engine::Turn;

constexpr float PI = 3.14159265f, LUMENS = 140;   // lux for each unit of light
constexpr float LAMP_AROUND = 2;                  // lux that one of its lights gives back, about
constexpr float FAR = 1.2f;                       // m: from there on it can be drawn simpler

/** Its parts that can have a colour of your own, in the order of PARTS in drone_nn/dress.py. */
enum Dye { ARMS, HOLDERS, MOTOR_CANS, PROPELLERS, BASE, BATTERY, CAMERA, SENSORS, DYES };

inline float degrees(float a) { return a * PI / 180; }
inline Turn about(float a) { return {std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a), 0, 0, 0, 1}; }
Turn times(const Turn& a, const Turn& b);

struct Craft {
  std::array<std::size_t, 5> parts{};             // of the movers' shapes: all that does not turn, and four propellers
  std::size_t simple = 0;                         // the first of them with far fewer triangles
  std::size_t lens = 0; int glow = 0;             // the clear lens of the light below, for while that is on, and its look
  float hung = 0;                                 // which way it faces in its shapes: the room maker hung it like that
};
/** Takes it from the room. simple: also the one for further off. */
Craft craftOf(engine::Window& window, const engine::StoredRoom& room, engine::Movers& movers, bool simple = false);

/** How bright its two lights are, 0 to 1: what of them glows, and what they light. exposure: of the picture; into: the movers'
 *  beams or spots, NULL for neither. For spots it is the room that ends them. */
void shine(engine::Movers& movers, Vec3 at, const Turn& turn, const std::array<float, 2>& lit, float exposure, std::vector<engine::Movers::Beam>* into, const engine::Solid* ends = nullptr);
/** The lens is full of light while its lamp is on: clear plastic is not seen in the dark, and its bright face would float. */
void fill(engine::Movers& movers, int glow, float lit, float exposure);
/** It darkens what is close to it. */
void darken(engine::Movers& movers, Vec3 at, const Turn& turn);

}  // namespace drone
