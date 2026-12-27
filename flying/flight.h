// Flies the drone the way the training does (drone_nn/hardware.py has the source of every figure): four motors with their
// delay, air drag, lift near surfaces, and the real weight. On top of that sits a stabiliser like the real drone's, so
// letting go levels it and holds it. What it touches is worked out by the engine.
#pragma once

#include <array>
#include <random>
#include <vector>

#include "engine/solid.h"

namespace drone {

using engine::Vec3;

constexpr float TICK = 0.001f, GRAVITY = 9.81f, MASS = 0.0435f, ARM = 0.0325f;
constexpr std::array<float, 4> SPINS{1, -1, 1, -1};
constexpr std::array<std::array<float, 2>, 4> MOTORS{{{1, -1}, {-1, -1}, {-1, 1}, {1, 1}}};       // m1 to m4: front right, rear right, rear left, front left
constexpr float BLADE = 0.0256f, BLADES_AT = 0.0168f;             // how far a propeller reaches, and how high it is, m

float thrustAt(float rpm);
float hoverRpm();

/** right, ahead: held speeds; leanRight, leanAhead: leans as long as it is held; climb, turn; all -1 to 1. top, strafe: the
 *  fastest it may fly ahead and sideways, m/s; spin: and turn, rad/s. boost: extra acceleration the way it is steered, or
 *  else the way it is going. */
struct Stick { bool boost = false; float top = 4.5f, strafe = 4.5f, spin = 2.2f, right = 0, ahead = 0, leanRight = 0, leanAhead = 0, climb = 0, turn = 0; };

/** A bump, for the sounds. prop: a spinning propeller did it. */
struct Hit { float speed; bool prop; };
/** Where it pushed against something, and how hard, N s. */
struct Press { Vec3 at, way; float much; };

class Flight {
public:
  /** Stands it down there, switched off, with a full battery. */
  Flight(engine::Solid& solid_, Vec3 start_, float turn_);

  void reset();
  /** Puts it there at once, hanging still in the air with its motors on. The battery stays as it is. */
  void place(Vec3 at, float way);
  /** Switches the motors on or off. Off in the air, it falls. */
  void power();
  /** One of its lights on or off, 0 ahead and 1 down: only by hand, never by themselves. It stays so until the drone is put back. */
  void light(std::size_t which);

  /** Before the ticks of a frame, one tick, and after them. between: other things are pushed and the world moves on. */
  void begin();
  void push(const Stick& stick);
  void felt();
  void end(float seconds);

  int body = -1;                                  // in the solid world
  engine::Moving now;
  Vec3 w;                                         // how it spins, seen from itself
  std::array<float, 4> rpm{}, angle{0, 1, 2, 3}, lift{1, 1, 1, 1};
  bool on = false, flown = false, crashed = false, landed = true, grounded = true;
  float charge = 1, volts = 4.2f, slide = 0;
  std::array<float, 2> lit{};
  std::vector<Hit> hits;
  std::vector<Press> pressed;
  float heading() const { return std::atan2(now.turn[3], now.turn[0]); }

private:
  std::array<float, 4> wanted(const Stick& stick);
  void drain(float seconds);
  void read();

  engine::Solid& solid;
  Vec3 start; float turn;
  float yaw = 0, hold = 0, over = 0, sat = 0, loose = 0;
  Vec3 sway;
  std::array<bool, 2> switched{};                 // its lights
  std::minstd_rand dice{7};
};

}  // namespace drone
