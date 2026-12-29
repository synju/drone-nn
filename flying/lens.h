// The drone's own camera: what its sensor makes of the room, on the screen.
#pragma once

#include <algorithm>
#include <array>
#include <optional>

#include "engine/cloud.h"
#include "engine/platform.h"
#include "kind.h"

namespace drone {

class Lens {
public:
  /** How high the room is drawn for it, and how wide. */
  static int high(const Kind& kind) { return std::min(2 * static_cast<int>(kind.pixels), 1280); }
  static int wide(const Kind& kind) { return static_cast<int>(static_cast<float>(high(kind)) * kind.wide + 0.5f); }

  /** The kind has to stay. */
  Lens(engine::Window& window, const Kind& kind);
  /** It looks along the drone's nose. */
  static engine::Eye eye(const Kind& kind, Vec3 at, const engine::Turn& turn);

  /** w: how the drone spins, seen from itself, rad/s; rpm: of its motors, which shake it; moment, seconds: now and since the last
   *  picture; settle: it is used to the light already; ring, dot: places in the room that are marked, seen through everything;
   *  lines: two upright ones, that far from the middle, 1 = half its height, 0 for none; cloud: points laid over it. */
  struct Now { Vec3 w; float rpm, moment, seconds; bool settle = false; std::optional<Vec3> ring{}, dot{}; float lines = 0; const engine::Cloud* cloud = nullptr; };
  /** From the room as light to a picture so many dots wide and high. at, turn: as for eye, for the marks. */
  engine::Texture develop(engine::Frame& frame, engine::Texture light, int across, int down, const Now& now, Vec3 at = {}, const engine::Turn& turn = {});

private:
  void lay(engine::Frame& frame, const engine::Cloud& cloud, Vec3 at, const engine::Turn& turn);

  engine::Window& window;
  const Kind& kind;
  engine::Program meter, lens, show, covers, dotted;
  std::array<engine::Texture, 2> meters; engine::Texture seen, whole, depth;
  int across_ = 0, down_ = 0; bool metered = false;
};

}  // namespace drone
