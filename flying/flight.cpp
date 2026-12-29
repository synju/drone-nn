#include "flight.h"

#include <algorithm>
#include <cmath>

namespace drone {

using engine::into, engine::outOf, engine::length, engine::dot, engine::cross;

namespace {

constexpr float CLIMB = 1.2f, SINK = 0.9f;        // full stick, m/s
// Extra acceleration: it leans up to 46 degrees and may go half as fast again as the sliders say.
const float BOOST_LEAN = std::tan(0.8f);
constexpr float BOOST_TOP = 1.5f;
constexpr float TOO_HARD = 2.4f;                  // m/s into something: the motors cut out

/** What belongs to x, from a table; ys for xs from 0 to 1 if there are none. */
float between(float x, std::span<const float> xs, std::span<const float> ys) {
  const auto at = [&](std::size_t k) { return xs.empty() ? static_cast<float>(k) / static_cast<float>(ys.size() - 1) : xs[k]; };
  std::size_t k = 1;
  while (k < ys.size() - 1 && x > at(k)) k++;
  return ys[k - 1] + (ys[k] - ys[k - 1]) * std::clamp((x - at(k - 1)) / (at(k) - at(k - 1)), 0.0f, 1.0f);
}
float sign(float v) { return v > 0 ? 1.0f : v < 0 ? -1.0f : 0.0f; }

/** The drone's outside as small balls, first those around each propeller. */
engine::Feel outside(const Kind& kind) {
  engine::Feel all;
  for (std::size_t m = 0; m < 4; m++) for (int n = 0; n < kind.round; n++) {
    const float k = static_cast<float>(n) * 2 * PI / static_cast<float>(kind.round);
    all.balls.push_back({kind.motor(m, kind.bladesAt) + Vec3{std::cos(k), std::sin(k), 0} * kind.roundAt, kind.roundSize});
  }
  for (const auto& [x, y, z, r] : kind.balls) all.balls.push_back({{x, y, z}, r});
  all.kg = kind.mass; all.turns = kind.inertia; all.grip = 0.4f; all.spring = 0.35f;
  return all;
}

}  // namespace

Flight::Flight(const Kind& kind_, engine::Solid& solid_, Vec3 start_, float turn_) : kind(kind_), solid(solid_), start(start_), turn(turn_) {
  now.turn = {std::cos(turn), -std::sin(turn), 0, std::sin(turn), std::cos(turn), 0, 0, 0, 1};
  body = solid.add(outside(kind), start, now.turn);
  reset();
}

void Flight::reset() {
  now = {start, {}, {}, {std::cos(turn), -std::sin(turn), 0, std::sin(turn), std::cos(turn), 0, 0, 0, 1}, false};
  solid.put(body, now);
  w = sway = {}; yaw = turn; hold = start.z; rpm = {}; angle = {0, 1, 2, 3};
  on = flown = crashed = false; landed = grounded = true; charge = 1; volts = kind.restVolts.back(); over = sat = loose = slide = 0;
  lit = {}; switched = {}; hits.clear(); pressed.clear();
}

void Flight::place(Vec3 at, float way) {
  now = {at, {}, {}, {std::cos(way), -std::sin(way), 0, std::sin(way), std::cos(way), 0, 0, 0, 1}, false};
  solid.put(body, now); solid.wake(body);
  w = sway = {}; yaw = way; hold = at.z; rpm.fill(kind.hoverRpm()); over = sat = slide = 0; loose = 1;
  on = charge > 0; flown = true; crashed = landed = grounded = false;
}

void Flight::power() {
  if (on) { on = false; solid.wake(body); return; }
  if (charge <= 0 || now.turn[8] < 0.5f) return;
  on = true; crashed = false; over = 0;
  landed = loose < 0.06f; hold = now.at.z; yaw = heading();
}

void Flight::light(std::size_t which) { switched[which] = !switched[which]; }

/** What the motors take out of the battery, and the voltage left under that load. */
void Flight::drain(float seconds) {
  const float resting = between(charge, {}, kind.restVolts);
  float amps = kind.lampAmps * (lit[0] + lit[1]);
  if (on) {
    float push = 0;
    amps += kind.boardWatts / resting + kind.boardAmps;
    for (const float one : rpm) { const float grams = kind.thrustAt(one) * 1000 / GRAVITY; push += grams; if (!kind.together) amps += kind.moreAmps * between(grams, kind.grams, kind.amps); }
    if (kind.together) amps += kind.moreAmps * between(push, kind.grams, kind.amps);
  }
  charge = std::max(0.0f, charge - amps * seconds / 3600 / kind.batteryAh);
  volts = between(charge, {}, kind.restVolts) - kind.sagOhms * amps;
  if (charge <= 0) on = false;
  const float full = charge > 0 ? std::clamp((volts - kind.lampVolts[0]) / (kind.lampVolts[1] - kind.lampVolts[0]), 0.0f, 1.0f) : 0;
  for (std::size_t k = 0; k < 2; k++) lit[k] = switched[k] ? full : 0;
}

void Flight::read() { now = solid.where(body); w = into(now.turn, now.spin); }

void Flight::begin() {
  hits.clear(); pressed.clear(); slide = 0;
  read();
  for (std::size_t k = 0; k < 4; k++) {           // air pushed back by what is right below
    const float low = solid.free(now.at + outOf(now.turn, kind.motor(k, kind.bladesAt)), {0, 0, -1}, kind.groundReach), part = kind.blade / (4 * std::max(low, kind.groundNearest));
    lift[k] = low < kind.groundReach ? 1 + 11.36859f * part * part : 1;
  }
}

void Flight::end(float seconds) { drain(seconds); }

/** What each motor should give, in newtons. */
std::array<float, 4> Flight::wanted(const Stick& stick) {
  const Vec3 v = now.speed; const auto& r = now.turn;
  yaw += stick.turn * stick.spin * TICK;
  const float ahead = heading();
  yaw = ahead + std::clamp(std::atan2(std::sin(yaw - ahead), std::cos(yaw - ahead)), -0.5f, 0.5f);
  const float c = std::cos(ahead), s = std::sin(ahead);
  // It never knows its own speed exactly, so it drifts about a little, as the real one does.
  std::uniform_real_distribution<float> evenly(-0.0019f, 0.0019f);
  sway = sway * (1 - TICK / 0.6f) + Vec3{evenly(dice), evenly(dice), evenly(dice)};
  /** The push one way, ahead or sideways: how it is held, how it leans, how fast it goes now and may go. */
  const auto along = [this](float held, float tip, float fast, float top) {
    // Leaning speeds it up, further for a higher top speed; close to that speed something holds it back.
    const float tilt = std::min(0.6f * std::sqrt(top / 4.7f), 0.62f), drag = kind.air.x / kind.mass, from = std::max(0.0f, top - (GRAVITY * std::tan(tilt) - drag * top) / 3), much = std::abs(tip);
    return (1 - much) * 3 * (held * top * (1 + drag / 3) - fast) + sign(tip) * GRAVITY * std::tan(tilt * much) - sign(fast) * much * 3 * std::max(0.0f, std::abs(fast) - from);
  };
  float front = along(stick.ahead, stick.leanAhead, c * (v.x + sway.x) + s * (v.y + sway.y), stick.top);
  float side = along(stick.right, stick.leanRight, s * (v.x + sway.x) - c * (v.y + sway.y), stick.strafe);
  if (stick.boost) {
    const float fast[2] = {c * v.x + s * v.y, s * v.x - c * v.y}, steered[2] = {stick.ahead + stick.leanAhead, stick.right + stick.leanRight};
    const float* way = std::hypot(steered[0], steered[1]) > 0.05f ? steered : std::hypot(fast[0], fast[1]) > 0.2f ? fast : nullptr;
    if (way) {
      const float far = std::hypot(way[0], way[1]), a = way[0] / far, b = way[1] / far, going = a * fast[0] + b * fast[1], across = b * fast[0] - a * fast[1];
      const float top = BOOST_TOP / std::hypot(a / stick.top, b / stick.strafe), more = std::clamp(3 * (top - going) + kind.air.x / kind.mass * top, 0.0f, GRAVITY * BOOST_LEAN);
      front = a * more - 1.5f * b * across; side = b * more + 1.5f * a * across;    // along that way as hard as it can; what goes across it dies out
    }
  }
  const float px = c * front + s * side, py = s * front - c * side, hard = std::min(1.0f, (stick.boost ? GRAVITY * BOOST_LEAN : 7) / std::max(std::hypot(px, py), 1e-6f));
  float rise = stick.climb * (stick.climb > 0 ? CLIMB : SINK);
  if (stick.climb != 0) hold = now.at.z + v.z * 0.15f; else rise = std::clamp(3 * (hold - now.at.z), -0.8f, 0.8f);
  const Vec3 f{px * hard, py * hard, std::clamp(6 * (rise - v.z - sway.z * 0.5f) + GRAVITY, 3.0f, 16.0f)}, up{r[2], r[5], r[8]};
  const float all = std::clamp(kind.mass * dot(f, up), 0.18f * kind.mass * GRAVITY, 4 * kind.most);
  // The way it should be turned, and how far off it is.
  const float cy = std::cos(yaw), sy = std::sin(yaw);
  const Vec3 z = engine::unit(f), y = engine::unit({-z.z * sy, z.z * cy, z.x * sy - z.y * cy}), x = cross(y, z);
  const Vec3 ex = into(r, x), ey = into(r, y), ez = into(r, z);
  const Vec3 wrong{(ez.y - ey.z) / 2, (ex.z - ez.x) / 2, (ey.x - ex.y) / 2};
  const Vec3 twist{kind.inertia.x * (-50 * wrong.x - 12 * w.x), kind.inertia.y * (-50 * wrong.y - 12 * w.y), kind.inertia.z * (-18 * wrong.z - 6 * (w.z - stick.turn * stick.spin))};
  std::array<float, 4> each{};
  for (std::size_t k = 0; k < 4; k++) each[k] = std::clamp(all / 4 + twist.x * MOTORS[k][1] / (4 * kind.arm) - twist.y * MOTORS[k][0] / (4 * kind.arm) - SPINS[k] * twist.z / (4 * kind.twist), kind.idle, kind.most);
  return each;
}

void Flight::push(const Stick& stick) {
  const auto& r = now.turn;
  const bool still = grounded && r[8] > 0.94f && length(now.speed) < 0.12f;
  sat = still ? sat + TICK : 0;
  loose = grounded ? 0 : loose + TICK;
  over = r[8] < 0 ? over + TICK : 0;
  if (over > 0.25f) crashed = true;               // on its back
  if (crashed) on = false;
  if (!on) { /* nothing to steer */ }
  else if (landed && stick.climb > 0.05f) { landed = false; flown = true; hold = now.at.z; yaw = heading(); }
  else if (stick.climb < -0.05f && sat > 0.2f) landed = true;
  if (on && landed && loose > 0.06f) { landed = false; hold = now.at.z; yaw = heading(); }       // slipped off: catch it
  // Standing on something the propellers turn slowly, ready to go.
  const bool flies = on && !landed;
  const std::array<float, 4> each = flies ? wanted(stick) : std::array<float, 4>{};

  Vec3 twist; float up = 0;
  const float idle = kind.rpmFor(kind.idle), most = kind.rpmFor(kind.most) * (kind.fullVolts > 0 ? std::clamp(volts / kind.fullVolts, 0.2f, 1.0f) : 1);          // a draining battery turns them less fast
  for (std::size_t k = 0; k < 4; k++) {
    // Asking for more than is needed makes up for the motors' delay.
    const float before = rpm[k], goal = !on ? 0 : landed ? idle : std::clamp(before + kind.eager * (kind.rpmFor(each[k]) - before), idle, most);
    // Switched off, only the air and what rubs in the motor slow it.
    const float rate = !on ? -((kind.slowsBySquare ? kind.slowDown : kind.twist * kind.square / kind.wheel) * before * before + kind.coasts)
      : goal >= before ? kind.speedUp * (goal - before) : kind.slowsBySquare ? kind.slowDown * (goal * goal - before * before) : kind.slowDown * (goal - before);
    rpm[k] = std::max(0.0f, before + TICK * rate);
    angle[k] = std::fmod(angle[k] + SPINS[k] * rpm[k] * TICK * PI / 30, 2 * PI);
    const float n = kind.thrustAt(rpm[k]) * lift[k];
    up += n; twist = twist + Vec3{MOTORS[k][1] * kind.arm * n, -MOTORS[k][0] * kind.arm * n, -SPINS[k] * (kind.twist * n + kind.wheel * (rpm[k] - before) / TICK)};
  }
  if (flies) solid.wake(body);                    // hovering quite still is not lying still
  const Vec3 own = into(r, now.speed);
  solid.push(body, outOf(r, {-kind.air.x * own.x, -kind.air.y * own.y, up - kind.air.z * own.z}), outOf(r, twist));
}

/** After the world moved on: where it is now, and what it touched. */
void Flight::felt() {
  read();
  if (!now.awake) { grounded = true; return; }
  grounded = false;
  for (const engine::Touching& one : solid.touching()) {
    if (one.one != body && one.other != body) continue;
    const bool first = one.one == body;
    const Vec3 way = first ? one.way : one.way * -1;
    if (way.z > 0.7f) grounded = true;
    if (one.into <= 0) continue;
    const int prop = first && one.ball >= 0 && one.ball < 4 * kind.round ? one.ball / kind.round : -1;
    const bool spinning = prop >= 0 && rpm[static_cast<std::size_t>(prop)] > 2000, room = first && one.other < 0;
    if (room) {
      slide = std::max(slide, one.along);
      if (one.into > TOO_HARD) crashed = true;
      if (pressed.size() < 40) pressed.push_back({one.at, way, kind.mass * one.into * (one.into > 0.25f ? 1.35f : 1)});
    }
    if (one.into > 0.12f || spinning) hits.push_back({one.into, spinning});
    if (!spinning) continue;
    const std::size_t k = static_cast<std::size_t>(prop);
    rpm[k] *= 0.985f;
    if (room) continue;                           // a blade strikes it on
    const Vec3 out = one.at - now.at - outOf(now.turn, kind.motor(k)), swept = cross({now.turn[2], now.turn[5], now.turn[8]}, out) * SPINS[k];
    if (const float far = length(swept); far > 1e-5f) solid.knock(one.other, one.at, swept * (kind.knocks / far));
  }
}

}  // namespace drone
