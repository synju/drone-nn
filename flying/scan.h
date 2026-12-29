// The drone's scanner: where its light hits the room, and the points that the drone puts in its 3D map from that.
#pragma once

#include <condition_variable>
#include <mutex>
#include <random>
#include <thread>

#include "engine/cloud.h"
#include "engine/solid.h"
#include "kind.h"

namespace drone {

class Scan {
public:
  /** All three have to stay. */
  Scan(const Kind& kind, const engine::Solid& solid, engine::Cloud& cloud);
  ~Scan();
  Scan(const Scan&) = delete;
  Scan& operator=(const Scan&) = delete;

  /** Looks around on the way to there, in a thread of its own. Nothing in the solid world may change until wait. body: the drone. */
  void go(const engine::Moving& now, int body, float seconds);
  void wait();
  /** Another flight: the map begins anew. After wait. */
  void anew();

private:
  void look();

  const Kind& kind;
  const engine::Solid& solid;
  engine::Cloud& cloud;
  std::mt19937 dice{std::random_device{}()};
  engine::Moving was, is; bool begun = false; int body_ = 0;
  Vec3 off;                                       // how wrong it is about where it is
  double fired = 0; float owed = 0, seconds_ = 0;
  std::mutex lock;                                // for the next two
  std::condition_variable news;
  bool busy = false, stop = false;
  std::thread worker;
};

}  // namespace drone
