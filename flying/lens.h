// The drone's own camera: what its sensor makes of the room, on the screen.
#pragma once

#include <array>
#include <optional>

#include "engine/platform.h"
#include "flight.h"

namespace drone {

class Lens {
public:
  static constexpr int VIEW = 640;                // how wide and high the room is drawn for it

  explicit Lens(engine::Window& window);
  /** It looks along the drone's nose, 26 mm ahead of its middle. */
  static engine::Eye eye(Vec3 at, const engine::Turn& turn);

  /** w: how the drone spins, seen from itself, rad/s; rpm: of its motors, which shake it; moment, seconds: now and since the last
   *  picture; settle: it is used to the light already; ring: a place in the room that is marked, seen through everything. */
  struct Now { Vec3 w; float rpm, moment, seconds; bool settle = false; std::optional<Vec3> ring{}; };
  /** From the room as light to a picture so many dots wide and high. at, turn: as for eye, for the ring. */
  engine::Texture develop(engine::Frame& frame, engine::Texture light, int across, int down, const Now& now, Vec3 at = {}, const engine::Turn& turn = {});

private:
  engine::Window& window;
  engine::Program meter, lens, show;
  std::array<engine::Texture, 2> meters; engine::Texture grey, whole;
  int wide = 0, high = 0; bool metered = false;
};

}  // namespace drone
