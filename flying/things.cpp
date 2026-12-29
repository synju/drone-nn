#include "things.h"

#include <algorithm>
#include <cmath>

namespace drone {

using engine::cross, engine::dot, engine::into, engine::length, engine::outOf;

namespace {
constexpr float AIR_WEIGHT = 1.2f;
constexpr float OFTEN = 4 * TICK;                 // seconds between two pushes of the wind
}

Wind::Wind(const Flight& flight, const engine::Solid& solid, float moment) : kind(flight.kind), from(flight.now.at), moment_(moment) {
  float push = 0;
  for (const float one : flight.rpm) push += kind.thrustAt(one);
  if (push < kind.stream[5]) return;                       // hardly anything
  first = std::sqrt(push / (2 * AIR_WEIGHT * 4 * PI * kind.blade * kind.blade));
  const auto& r = flight.now.turn;
  down = {-r[2], -r[5], -r[8]};
  ground = down.z < -0.5f ? solid.free(from, {0, 0, -1}, 2.5f) : 2.5f;
}

Vec3 Wind::at(Vec3 place, bool flat) const {
  const Vec3 to = place - from;
  const float d = dot(to, down), ahead = std::max(d, 0.0f);
  const Vec3 side = to - down * d;
  const float out = std::max(length(side), 1e-6f), wide = kind.stream[0] + 0.14f * ahead, fast = 2 * first * std::min(1.0f, kind.stream[1] / (ahead + kind.stream[2])), high = place.z - from.z + ground;
  const float gust = 0.75f + 0.5f * std::sin(moment_ * 23 + place.x * 31 + place.y * 17) * std::sin(moment_ * 9.1f + place.y * 40);
  Vec3 air;
  if (d > 0) air = down * (fast * std::exp(-(out / wide) * (out / wide)) * (ground < 2.4f ? std::clamp(high / 0.12f, 0.0f, 1.0f) : 1));
  if (ground < 2.4f && high > -0.05f && high < 0.3f) {
    const float w = kind.stream[0] + 0.14f * ground, much = 2 * first * std::min(1.0f, kind.stream[1] / (ground + kind.stream[2])) * 0.9f * std::min(out / w, w / out) * std::exp(-std::max(high, 0.0f) / kind.stream[3]) * gust;
    air.x += side.x / out * much; air.y += side.y / out * much;
    if (flat) air.z += 0.45f * much;
  }
  return air;
}

Things::Things(const engine::StoredRoom& room, engine::Solid& solid_) : solid(solid_) {
  for (const engine::StoredRoom::Hanging& one : room.hangs) hung.push_back({one});
  for (const engine::Box& one : room.pieces) low = std::min(low, one.low.z);
  for (const engine::StoredRoom::Loose& about : room.loose) {
    const float m = about.grams / 1000;
    const Vec3 a = about.axis, half = about.half;
    engine::Feel feel;
    feel.kg = m; feel.grip = 0.4f; feel.spring = 0.25f; feel.rolls = 0.9f;
    One one{-1, about.kind == "flat", m, length(half), std::min({half.x, half.y, half.z}), {}, about.at, about.turn, {}};
    if (about.kind == "round") {
      const float r = (about.start + about.end) / 2, h = about.high, across = m * (r * r / 2 + h * h / 12);
      const auto turns = [&](float k) { return across + (m * r * r - across) * k * k; };
      const auto area = [&](float k) { return 2 * r * h * std::sqrt(std::max(1 - k * k, 0.0f)) + PI * r * r * std::abs(k); };
      feel.axis = a; feel.start = about.start; feel.end = about.end; feel.high = h; feel.turns = {turns(a.x), turns(a.y), turns(a.z)};
      one.area = {area(a.x), area(a.y), area(a.z)}; one.feel = {a * (h * 0.3f), a * (h * -0.3f)}; one.thick = r;
    } else if (about.kind == "ball") {
      const float r = about.start, k = 0.5f * m * r * r, s = PI * r * r;
      feel.balls = {{{}, r}}; feel.turns = {k, k, k}; feel.rolls = 5;             // a dented can does not roll on for ever
      one.area = {s, s, s}; one.feel = {{0, 0, 0.004f}}; one.thick = r;
    } else {
      const float x = half.x, y = half.y, z = half.z;
      feel.half = half; feel.turns = {m / 3 * (y * y + z * z), m / 3 * (x * x + z * z), m / 3 * (x * x + y * y)};
      one.area = {4 * y * z, 4 * x * z, 4 * x * y}; one.feel = {{x * 0.7f, 0, 0}, {x * -0.7f, 0, 0}, {0, y * 0.7f, 0}, {0, y * -0.7f, 0}};
    }
    one.body = solid.add(feel, about.at, about.turn);
    all.push_back(std::move(one));
  }
}

/** Air that streams past: at a few places, so it turns and tips over as well. */
Vec3 Things::blown(const One& one, const engine::Moving& now, const Wind& wind, Vec3& twist) const {
  Vec3 sum;
  for (const Vec3 place : one.feel) {
    const Vec3 off = outOf(now.turn, place), by = into(now.turn, wind.at(now.at + off, one.flat) - now.speed - cross(now.spin, off));
    const float fast = length(by);
    const auto push = [&](float a, float area) { const float most = 0.3f * one.kg * std::abs(a) / OFTEN; return std::clamp(0.5f * AIR_WEIGHT * 1.1f * area / static_cast<float>(one.feel.size()) * fast * a, -most, most); };
    const Vec3 force = outOf(now.turn, {push(by.x, one.area.x), push(by.y, one.area.y), push(by.z, one.area.z)});
    sum = sum + force; twist = twist + cross(off, force);
  }
  return sum;
}

void Things::blow(const Wind& wind, Vec3 from, bool often) {
  if (!wind.any() || !often) return;
  for (const One& one : all) {
    const engine::Moving now = solid.where(one.body);
    if (!now.awake && length(now.at - from) > wind.reach()) continue;
    Vec3 twist;
    const Vec3 force = blown(one, now, wind, twist);
    if (!now.awake) { if (length(force) + length(twist) / std::max(one.size, 0.01f) < 0.3f * one.kg * GRAVITY) continue; solid.wake(one.body); }
    solid.push(one.body, force * (OFTEN / TICK), twist * (OFTEN / TICK));
  }
}

void Things::end(const Wind& wind, const std::vector<Press>& pressed, float seconds) {
  for (const One& one : all) if (solid.where(one.body).at.z < low - 0.2f) solid.put(one.body, {one.home, {}, {}, one.turn, false});

  for (Hung& one : hung) {
    const auto& [box, pivot, grams] = one.about;
    const float far = pivot.z - box.low.z, heavy = grams / 1000 * far * 0.6f;
    for (const Press& it : pressed) if (engine::holds(box, it.at, 0.02f)) {
      const float drop = std::max(pivot.z - it.at.z, 0.05f);
      one.rate[0] -= it.way.x * it.much * drop / (heavy * far); one.rate[1] -= it.way.y * it.much * drop / (heavy * far);
    }
    const Vec3 air = wind.any() ? wind.at({pivot.x, pivot.y, box.low.z + 0.05f}, false) : Vec3{};
    one.rate[0] += 0.5f * AIR_WEIGHT * 0.005f * air.x * std::abs(air.x) / heavy * seconds; one.rate[1] += 0.5f * AIR_WEIGHT * 0.005f * air.y * std::abs(air.y) / heavy * seconds;
    if (std::abs(one.lean[0]) + std::abs(one.lean[1]) + std::abs(one.rate[0]) + std::abs(one.rate[1]) < 0.002f) { one.lean[0] = one.lean[1] = one.rate[0] = one.rate[1] = 0; continue; }
    for (std::size_t i = 0; i < 2; i++) {
      one.rate[i] = std::clamp(one.rate[i] - (GRAVITY / (far * 0.8f) * std::sin(one.lean[i]) + 0.45f * one.rate[i]) * seconds, -5.0f, 5.0f);
      one.lean[i] = std::clamp(one.lean[i] + one.rate[i] * seconds, -1.0f, 1.0f);
    }
  }
}

std::vector<engine::Movers::Sway> Things::swinging() const {
  std::vector<engine::Movers::Sway> most;
  for (const Hung& one : hung) if (one.lean[0] != 0 || one.lean[1] != 0) {
    const auto& [box, pivot, grams] = one.about;
    most.push_back({pivot, std::max(box.high.x - box.low.x, box.high.y - box.low.y) / 2 + 0.01f, one.lean[0], one.lean[1], box.low.z - 0.01f});
  }
  std::sort(most.begin(), most.end(), [](const auto& a, const auto& b) { return std::hypot(a.x, a.y) > std::hypot(b.x, b.y); });
  if (most.size() > engine::Movers::SWAYS) most.resize(engine::Movers::SWAYS);
  return most;
}

}  // namespace drone
