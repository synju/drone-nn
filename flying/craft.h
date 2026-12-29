// What the drone looks like, for everything that shows one: its shapes, its lights and what it darkens.
#pragma once

#include <array>
#include <cmath>
#include <vector>

#include "engine/movers.h"
#include "kind.h"

namespace drone {

using engine::Turn;

constexpr float LUMENS = 140;   // lux for each unit of light
constexpr float LAMP_AROUND = 2;                  // lux that one of its lights gives back, about

inline float degrees(float a) { return a * PI / 180; }
inline Turn about(float a) { return {std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a), 0, 0, 0, 1}; }
Turn times(const Turn& a, const Turn& b);

struct Craft {
  std::array<std::size_t, 9> parts{};             // of the movers' shapes: all that does not turn, the middles of four propellers, and their blades
  std::size_t simple = 0;                         // the first of them with far fewer triangles
  std::size_t lens = 0; int glow = 0;             // the clear lens of the light below, for while that is on, and its look
};
/** Its materials with their pictures: read once, and used in every room. */
struct Paints { std::vector<engine::Movers::Own> all; engine::Texture white; };
Paints paintsOf(engine::Window& window, const Kind& kind);
/** Its shapes, as blender/look_of.py wrote them. simple: also the one for further off. */
Craft craftOf(engine::Window& window, const Kind& kind, const Paints& paints, const engine::StoredRoom& room, engine::Movers& movers, bool simple = false);

/** How bright its two lights are, 0 to 1: what of them glows, and what they light. exposure: of the picture; into: the movers'
 *  beams or spots, NULL for neither. For spots it is the room that ends them. */
void shine(engine::Movers& movers, const Kind& kind, Vec3 at, const Turn& turn, const std::array<float, 2>& lit, float exposure, std::vector<engine::Movers::Beam>* into, const engine::Solid* ends = nullptr);
/** The lens is full of light while its lamp is on: clear plastic is not seen in the dark, and its bright face would float. */
void fill(engine::Movers& movers, int glow, float lit, float exposure);
/** It darkens what is close to it. */
void darken(engine::Movers& movers, const Kind& kind, Vec3 at, const Turn& turn);

}  // namespace drone
