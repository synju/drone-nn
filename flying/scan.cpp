#include "scan.h"

#include <algorithm>
#include <cmath>

namespace drone {

using engine::length, engine::outOf;

namespace {
constexpr float LATEST = 1.0f / 30;               // s of points in one picture at most: when pictures take longer some are left out
constexpr double GOLDEN = 0.6180339887498949;
}  // namespace

Scan::Scan(const Kind& kind_, const engine::Solid& solid_, engine::Cloud& cloud_) : kind(kind_), solid(solid_), cloud(cloud_) {
  worker = std::thread([this] {
    for (std::unique_lock held(lock);;) {
      news.wait(held, [&] { return busy || stop; });
      if (stop) return;
      held.unlock(); look(); held.lock();
      busy = false;
      news.notify_all();
    }
  });
}
Scan::~Scan() {
  { const std::lock_guard held(lock); stop = true; }
  news.notify_all();
  worker.join();
}

void Scan::go(const engine::Moving& now, int body, float seconds) {
  was = begun ? is : now; is = now; begun = true; body_ = body; seconds_ = seconds;
  { const std::lock_guard held(lock); busy = true; }
  news.notify_all();
}
void Scan::wait() { std::unique_lock held(lock); news.wait(held, [&] { return !busy; }); }

void Scan::anew() {
  std::normal_distribution<float> any(0, kind.scanner.off);
  off = {any(dice), any(dice), any(dice)};
  begun = false;
  cloud.clear();
}

void Scan::look() {
  const Kind::Scanner& its = kind.scanner;
  std::normal_distribution<float> any(0, 1);
  // What it believes about its place wanders slowly.
  const float keep = std::exp(-seconds_ / its.offSeconds), much = its.off * std::sqrt(1 - keep * keep);
  off = off * keep + Vec3{any(dice), any(dice), any(dice)} * much;
  owed += std::min(seconds_, LATEST) * its.points;
  const int many = static_cast<int>(owed); owed -= static_cast<float>(many);
  for (int k = 0; k < many; k++) {
    const float part = (static_cast<float>(k) + 0.5f) / static_cast<float>(many);
    engine::Moving at = is;
    at.at = was.at + (is.at - was.at) * part;
    for (std::size_t i = 0; i < 9; i++) at.turn[i] = was.turn[i] + (is.turn[i] - was.turn[i]) * part;
    // 40 lines around in each round, bent and never at the same height again. How the real one draws them its maker does not say.
    fired += 40.0 / (its.seconds * its.points);
    if (fired > 1e7) fired -= 1e7;
    const double line = std::floor(fired); const float turned = static_cast<float>(fired - line) * 2 * PI;
    float up = static_cast<float>(std::fmod(line * GOLDEN, 1.0)) + 0.05f * std::sin(3 * turned + static_cast<float>(std::fmod(line * 0.7548776662, 1.0)) * 2 * PI);
    up -= std::floor(up);
    const float high = its.low + (its.high - its.low) * up;
    Vec3 way = outOf(at.turn, {std::cos(high) * std::cos(turned), std::cos(high) * std::sin(turned), std::sin(high)});
    way = way * (1 / std::max(length(way), 1e-6f));
    const Vec3 from = at.at + outOf(at.turn, its.at);
    const float far = solid.reach(from, way, its.reach, body_);
    if (far >= its.reach || far < its.blind) continue;
    const float error = its.errorNear + (its.error - its.errorNear) * std::clamp((far - 0.2f) / 0.8f, 0.0f, 1.0f);
    cloud.add(from + way * (far + error * any(dice)) + off);
  }
}

}  // namespace drone
