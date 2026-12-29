// Light things that can be knocked over and blown about: cans, cups, packets, paper. Which there are, and where: loose_of in
// live.py of the asset library. The engine works out how they move; here is what the propellers do to the air around them.
#pragma once

#include <memory>
#include <vector>

#include "engine/around.h"
#include "engine/movers.h"
#include "engine/solid.h"
#include "flight.h"

namespace drone {

/** What the propellers do to the air: a stream down that gets wider and slower, and along the ground outwards. */
class Wind {
public:
  /** The flight has to stay. */
  Wind(const Flight& flight, const engine::Solid& solid, float moment);
  bool any() const { return first > 0; }
  float reach() const { return kind.stream[4]; }
  Vec3 at(Vec3 place, bool flat) const;           // flat: it gets under the edge of paper

private:
  const Kind& kind;
  Vec3 from, down;
  float first = 0, ground = 0, moment_ = 0;
};

class Things {
public:
  Things(const engine::StoredRoom& room, engine::Solid& solid_);

  /** Those that lie near it feel the air; the rest costs nothing. Before each tick. */
  void blow(const Wind& wind, Vec3 from, bool often);
  /** After a frame: what hangs swings on, and what fell out of the world comes back. pressed: where the drone pushed. */
  void end(const Wind& wind, const std::vector<Press>& pressed, float seconds);
  /** The most swung of what hangs. */
  std::vector<engine::Movers::Sway> swinging() const;
  engine::Moving where(std::size_t which) const { return solid.where(all[which].body); }
  std::size_t many() const { return all.size(); }
  bool flat(std::size_t which) const { return all[which].flat; }
  float thick(std::size_t which) const { return all[which].thick; }

private:
  struct One { int body; bool flat; float kg, size, thick; Vec3 area, home; engine::Turn turn; std::vector<Vec3> feel; };
  Vec3 blown(const One& one, const engine::Moving& now, const Wind& wind, Vec3& twist) const;

  struct Hung { engine::StoredRoom::Hanging about; float lean[2]{}, rate[2]{}; };

  engine::Solid& solid;
  std::vector<One> all;
  std::vector<Hung> hung;
  float low = 0;
};

}  // namespace drone
