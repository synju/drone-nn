// Which drone it is: every figure that differs from one to the next. The app sends them as text, see told() in
// drone_nn/drones/__init__.py; what each means and where it comes from is in that drone's file there.
#pragma once

#include <array>
#include <span>
#include <string>
#include <vector>

#include "engine/solid.h"

namespace drone {

using engine::Vec3;

constexpr float PI = 3.14159265f, TICK = 0.001f, GRAVITY = 9.81f;
constexpr std::array<float, 4> SPINS{1, -1, 1, -1};
constexpr std::array<std::array<float, 2>, 4> MOTORS{{{1, -1}, {-1, -1}, {-1, 1}, {1, 1}}};       // m1 to m4: front right, rear right, rear left, front left

struct Kind {
  /** Throws std::runtime_error if something is missing. */
  explicit Kind(const char* told);

  std::string look;                               // the folder its look is in, see craft.cpp
  std::size_t propellers = 0;                     // which of its parts they are

  float mass, arm, blade, bladesAt, twist; Vec3 inertia;
  float linear, square, most, idle, wheel, speedUp, slowDown; bool slowsBySquare; float coasts, eager, fullVolts; Vec3 air;        // motors: newtons by rpm, at most, turning slowly; wheel: N m for each rpm a second
  std::vector<float> grams, amps; bool together; float moreAmps, boardWatts, boardAmps;
  std::vector<float> restVolts; float sagOhms, batteryAh, lampAmps; std::array<float, 2> lampVolts;
  float groundNearest, groundReach;
  int round; float roundAt, roundSize; std::vector<std::array<float, 4>> balls; float knocks;      // its outside

  float standsAt; std::array<float, 2> feet; float tall; std::array<float, 3> needs; std::array<float, 2> edge;
  float zoom; std::array<float, 2> zooms, beside; float nearest, tight, loud;
  std::array<float, 6> stream; std::vector<float> tones;

  float far, cell; std::array<float, 9> dark; float seat, larger;
  struct Light { Vec3 at, glows; float size; };
  std::array<Light, 2> lights;                    // ahead and down

  Vec3 eyeAt;
  float half, bend, read, light, fill, amplify, pixels, full, before, after; std::array<float, 2> soft; float stripes, wide; bool colour;       // wide: how much wider its picture is than high

  /** Its scanner; points 0: it has none. off, offSeconds: how wrong the drone is about its place, and how quickly that changes; cell: of the map shown. */
  struct Scanner { Vec3 at; float low, high, blind, reach, error, errorNear, points, seconds, off, offSeconds, cell; } scanner;

  float rpmFor(float newtons) const;
  float thrustAt(float rpm) const;
  float hoverRpm() const { return hover; }
  Vec3 motor(std::size_t which, float z = 0) const { return {MOTORS[which][0] * arm, MOTORS[which][1] * arm, z}; }

private:
  float hover = 0;
};

}  // namespace drone
