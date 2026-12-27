#include "flight.h"

#include <algorithm>
#include <cmath>

namespace drone {

using engine::into, engine::outOf, engine::length, engine::dot, engine::cross;

namespace {

constexpr float PI = 3.14159265f, TWIST = 0.00516f;
constexpr Vec3 INERTIA{1.78e-5f, 2.04e-5f, 3.29e-5f};
constexpr float LINEAR = -7.167227176573658e-7f, SQUARE = 2.9401303690194613e-10f, SPEED_UP = 11.374753209400291f, SLOW_DOWN = 0.00037867688499079635f;
constexpr float THRUST_MOST = 0.18f, THRUST_IDLE = 0.0193f, WHEEL = 38.93e-9f * 2 * PI / 60;
constexpr Vec3 AIR{0.0152f, 0.0152f, 0.022f};

// Battery: a full one hovers about three and a half minutes. Current for a total thrust in grams, then volts for what is left.
constexpr std::array<float, 17> GRAMS{0, 1.6f, 4.8f, 7.9f, 10.9f, 13.9f, 17.3f, 21, 24.4f, 28.6f, 32.8f, 37.3f, 41.7f, 46, 51.9f, 57.9f, 75}, AMPS{0.24f, 0.37f, 0.56f, 0.75f, 0.94f, 1.15f, 1.37f, 1.59f, 1.83f, 2.11f, 2.39f, 2.71f, 3.06f, 3.46f, 3.88f, 4.44f, 6.04f};
constexpr std::array<float, 11> TENTHS{0, 0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f, 0.9f, 1}, REST_VOLTS{3, 3.78f, 3.83f, 3.87f, 3.89f, 3.92f, 3.96f, 4, 4.04f, 4.1f, 4.2f};
constexpr float KIT_AMPS = 7.0f / 6, SAG_OHMS = (4.01f - 3.3f) / (4.44f - 0.24f), BATTERY_AH = 0.25f, SENSOR_AMPS = 6 * 0.313f / 3.3f;      // the six 3D sensors
constexpr float LAMP_AMPS = 0.35f, LAMP_OUT = 2.75f, LAMP_FULL = 3.05f;             // each of its two lights; volts

constexpr float CLIMB = 1.2f, SINK = 0.9f;        // full stick, m/s
// Extra acceleration: it leans up to 46 degrees, which takes 86% of all its thrust and leaves the rest for steering, and
// may go half as fast again as the sliders say.
const float BOOST_LEAN = std::tan(0.8f);
constexpr float BOOST_TOP = 1.5f;
constexpr float TOO_HARD = 2.4f;                  // m/s into something: the motors cut out

template <std::size_t N> float between(float x, const std::array<float, N>& xs, const std::array<float, N>& ys) {
  std::size_t k = 1;
  while (k < N - 1 && x > xs[k]) k++;
  return ys[k - 1] + (ys[k] - ys[k - 1]) * std::clamp((x - xs[k - 1]) / (xs[k] - xs[k - 1]), 0.0f, 1.0f);
}
float rpmFor(float n) { return n > 0 ? (-LINEAR + std::sqrt(LINEAR * LINEAR + 4 * SQUARE * n)) / (2 * SQUARE) : 0; }
const float RPM_MOST = rpmFor(THRUST_MOST), RPM_IDLE = rpmFor(THRUST_IDLE);
float sign(float v) { return v > 0 ? 1.0f : v < 0 ? -1.0f : 0.0f; }

/** The drone's outside as small balls, first eight around each propeller. */
engine::Feel outside() {
  engine::Feel all;
  const auto one = [&](float x, float y, float z, float r) { all.balls.push_back({{x, y, z}, r}); };
  const auto four = [&](float x, float y, float z, float r) { for (const float a : {1.0f, -1.0f}) for (const float b : {1.0f, -1.0f}) one(a * x, b * y, z, r); };
  for (const auto& [a, b] : MOTORS) for (int n = 0; n < 8; n++) { const float k = static_cast<float>(n) * PI / 4; one(a * ARM + 0.0235f * std::cos(k), b * ARM + 0.0235f * std::sin(k), BLADES_AT, 0.002f); }
  four(0.034f, 0.034f, -0.0097f, 0.0028f); four(0.0245f, 0.0135f, -0.004f, 0.0035f); four(0.0085f, 0.0115f, -0.01f, 0.0025f); four(0.0105f, 0.0105f, 0.0185f, 0.0025f);
  for (const float s : {-0.0035f, 0.0035f}) for (const float far : {0.0192f, -0.0192f}) { one(far, s, 0.0195f, 0.002f); one(s, far, 0.0195f, 0.002f); }       // the 3D sensors
  one(0.0262f, 0, -0.004f, 0.0074f);              // the camera, as far as its picture begins: it never looks inside things
  one(0.0165f, 0.004f, -0.0083f, 0.0017f); one(0.0165f, -0.004f, -0.0083f, 0.0017f);
  all.kg = MASS; all.turns = INERTIA; all.grip = 0.4f; all.spring = 0.35f;
  return all;
}
int propOf(int ball) { return ball >= 0 && ball < 32 ? ball / 8 : -1; }

}  // namespace

float thrustAt(float rpm) { return std::max(LINEAR * rpm + SQUARE * rpm * rpm, 0.0f); }
float hoverRpm() { static const float rpm = rpmFor(MASS * GRAVITY / 4); return rpm; }

Flight::Flight(engine::Solid& solid_, Vec3 start_, float turn_) : solid(solid_), start(start_), turn(turn_) {
  now.turn = {std::cos(turn), -std::sin(turn), 0, std::sin(turn), std::cos(turn), 0, 0, 0, 1};
  body = solid.add(outside(), start, now.turn);
  reset();
}

void Flight::reset() {
  now = {start, {}, {}, {std::cos(turn), -std::sin(turn), 0, std::sin(turn), std::cos(turn), 0, 0, 0, 1}, false};
  solid.put(body, now);
  w = sway = {}; yaw = turn; hold = start.z; rpm = {}; angle = {0, 1, 2, 3};
  on = flown = crashed = false; landed = grounded = true; charge = 1; volts = 4.2f; over = sat = loose = slide = 0;
  lit = {}; switched = {}; hits.clear(); pressed.clear();
}

void Flight::place(Vec3 at, float way) {
  now = {at, {}, {}, {std::cos(way), -std::sin(way), 0, std::sin(way), std::cos(way), 0, 0, 0, 1}, false};
  solid.put(body, now); solid.wake(body);
  w = sway = {}; yaw = way; hold = at.z; rpm.fill(hoverRpm()); over = sat = slide = 0; loose = 1;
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
  float push = 0;
  for (const float one : rpm) push += thrustAt(one);
  const float amps = (on ? KIT_AMPS * between(push * 1000 / GRAVITY, GRAMS, AMPS) + SENSOR_AMPS : 0) + LAMP_AMPS * (lit[0] + lit[1]);
  charge = std::max(0.0f, charge - amps * seconds / 3600 / BATTERY_AH);
  volts = between(charge, TENTHS, REST_VOLTS) - SAG_OHMS * amps;
  if (charge <= 0) on = false;
  const float full = charge > 0 ? std::clamp((volts - LAMP_OUT) / (LAMP_FULL - LAMP_OUT), 0.0f, 1.0f) : 0;
  for (std::size_t k = 0; k < 2; k++) lit[k] = switched[k] ? full : 0;
}

void Flight::read() { now = solid.where(body); w = into(now.turn, now.spin); }

void Flight::begin() {
  hits.clear(); pressed.clear(); slide = 0;
  read();
  for (std::size_t k = 0; k < 4; k++) {           // air pushed back by what is right below
    const float low = solid.free(now.at + outOf(now.turn, {MOTORS[k][0] * ARM, MOTORS[k][1] * ARM, BLADES_AT}), {0, 0, -1}, 0.3f), part = 0.0255f / (4 * std::max(low, 0.0378f));
    lift[k] = low < 0.3f ? 1 + 11.36859f * part * part : 1;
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
  const auto along = [](float held, float tip, float fast, float top) {
    // Leaning speeds it up, further for a higher top speed; close to that speed something holds it back.
    const float tilt = std::min(0.6f * std::sqrt(top / 4.7f), 0.62f), drag = AIR.x / MASS, from = std::max(0.0f, top - (GRAVITY * std::tan(tilt) - drag * top) / 3), much = std::abs(tip);
    return (1 - much) * 3 * (held * top * (1 + drag / 3) - fast) + sign(tip) * GRAVITY * std::tan(tilt * much) - sign(fast) * much * 3 * std::max(0.0f, std::abs(fast) - from);
  };
  float front = along(stick.ahead, stick.leanAhead, c * (v.x + sway.x) + s * (v.y + sway.y), stick.top);
  float side = along(stick.right, stick.leanRight, s * (v.x + sway.x) - c * (v.y + sway.y), stick.strafe);
  if (stick.boost) {
    const float fast[2] = {c * v.x + s * v.y, s * v.x - c * v.y}, steered[2] = {stick.ahead + stick.leanAhead, stick.right + stick.leanRight};
    const float* way = std::hypot(steered[0], steered[1]) > 0.05f ? steered : std::hypot(fast[0], fast[1]) > 0.2f ? fast : nullptr;
    if (way) {
      const float far = std::hypot(way[0], way[1]), a = way[0] / far, b = way[1] / far, going = a * fast[0] + b * fast[1], across = b * fast[0] - a * fast[1];
      const float top = BOOST_TOP / std::hypot(a / stick.top, b / stick.strafe), more = std::clamp(3 * (top - going) + AIR.x / MASS * top, 0.0f, GRAVITY * BOOST_LEAN);
      front = a * more - 1.5f * b * across; side = b * more + 1.5f * a * across;    // along that way as hard as it can; what goes across it dies out
    }
  }
  const float px = c * front + s * side, py = s * front - c * side, hard = std::min(1.0f, (stick.boost ? GRAVITY * BOOST_LEAN : 7) / std::max(std::hypot(px, py), 1e-6f));
  float rise = stick.climb * (stick.climb > 0 ? CLIMB : SINK);
  if (stick.climb != 0) hold = now.at.z + v.z * 0.15f; else rise = std::clamp(3 * (hold - now.at.z), -0.8f, 0.8f);
  const Vec3 f{px * hard, py * hard, std::clamp(6 * (rise - v.z - sway.z * 0.5f) + GRAVITY, 3.0f, 16.0f)}, up{r[2], r[5], r[8]};
  const float all = std::clamp(MASS * dot(f, up), 0.08f, 4 * THRUST_MOST);
  // The way it should be turned, and how far off it is.
  const float cy = std::cos(yaw), sy = std::sin(yaw);
  const Vec3 z = engine::unit(f), y = engine::unit({-z.z * sy, z.z * cy, z.x * sy - z.y * cy}), x = cross(y, z);
  const Vec3 ex = into(r, x), ey = into(r, y), ez = into(r, z);
  const Vec3 wrong{(ez.y - ey.z) / 2, (ex.z - ez.x) / 2, (ey.x - ex.y) / 2};
  const Vec3 twist{INERTIA.x * (-50 * wrong.x - 12 * w.x), INERTIA.y * (-50 * wrong.y - 12 * w.y), INERTIA.z * (-18 * wrong.z - 6 * (w.z - stick.turn * stick.spin))};
  std::array<float, 4> each{};
  for (std::size_t k = 0; k < 4; k++) each[k] = std::clamp(all / 4 + twist.x * MOTORS[k][1] / (4 * ARM) - twist.y * MOTORS[k][0] / (4 * ARM) - SPINS[k] * twist.z / (4 * TWIST), THRUST_IDLE, THRUST_MOST);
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
  for (std::size_t k = 0; k < 4; k++) {
    // Asking for more than is needed makes up for the motors' delay.
    const float before = rpm[k], goal = !on ? 0 : landed ? RPM_IDLE : std::clamp(before + 2.5f * (rpmFor(each[k]) - before), RPM_IDLE, RPM_MOST);
    rpm[k] = std::max(0.0f, before + TICK * (goal >= before ? SPEED_UP * (goal - before) : SLOW_DOWN * (goal * goal - before * before) - (on ? 0.0f : 400.0f)));
    angle[k] = std::fmod(angle[k] + SPINS[k] * rpm[k] * TICK * PI / 30, 2 * PI);
    const float n = thrustAt(rpm[k]) * lift[k];
    up += n; twist = twist + Vec3{MOTORS[k][1] * ARM * n, -MOTORS[k][0] * ARM * n, -SPINS[k] * (TWIST * n + WHEEL * (rpm[k] - before) / TICK)};
  }
  if (flies) solid.wake(body);                    // hovering quite still is not lying still
  const Vec3 own = into(r, now.speed);
  solid.push(body, outOf(r, {-AIR.x * own.x, -AIR.y * own.y, up - AIR.z * own.z}), outOf(r, twist));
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
    const int prop = first ? propOf(one.ball) : -1;
    const bool spinning = prop >= 0 && rpm[static_cast<std::size_t>(prop)] > 2000, room = first && one.other < 0;
    if (room) {
      slide = std::max(slide, one.along);
      if (one.into > TOO_HARD) crashed = true;
      if (pressed.size() < 40) pressed.push_back({one.at, way, MASS * one.into * (one.into > 0.25f ? 1.35f : 1)});
    }
    if (one.into > 0.12f || spinning) hits.push_back({one.into, spinning});
    if (!spinning) continue;
    const std::size_t k = static_cast<std::size_t>(prop);
    rpm[k] *= 0.985f;
    if (room) continue;                           // a blade strikes it on
    const Vec3 out = one.at - now.at - outOf(now.turn, {MOTORS[k][0] * ARM, MOTORS[k][1] * ARM, 0}), swept = cross({now.turn[2], now.turn[5], now.turn[8]}, out) * SPINS[k];
    if (const float far = length(swept); far > 1e-5f) solid.knock(one.other, one.at, swept * (0.0035f * 0.35f / far));
  }
}

}  // namespace drone
