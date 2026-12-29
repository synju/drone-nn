// The drone in a room of the engine: stands it on the floor, flies it with the controller, and shows it from behind or what
// its own camera sees.
#include "flying.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <memory>
#include <mutex>
#include <string>

#include "embed/guest.h"
#include "engine/around.h"
#include "engine/movers.h"
#include "engine/solid.h"
#include "flight.h"
#include "craft.h"
#include "lens.h"
#include "scan.h"
#include "sound.h"
#include "things.h"

namespace drone {


using engine::Eye, engine::Movers, engine::StoredRoom, engine::Texture, engine::Turn, engine::outOf, engine::length;

namespace {

float soon(float seconds, float rate) { return 1 - std::exp(-seconds * rate); }
float smooth(float a, float b, float x) { const float t = std::clamp((x - a) / (b - a), 0.0f, 1.0f); return t * t * (3 - 2 * t); }

struct Two { float x, y; };
/** A little slack around the middle, and gentle at first. */
Two eased(float x, float y) {
  const float far = std::hypot(x, y), used = std::clamp((far - 0.14f) / 0.84f, 0.0f, 1.0f), size = used * (0.45f + 0.55f * used * used);
  return far > 0 ? Two{x / far * size, y / far * size} : Two{0, 0};
}

enum Pad { LEFT_X, LEFT_Y, LEFT_TRIGGER, RIGHT_X, RIGHT_Y, RIGHT_TRIGGER, LEFT_BUMPER, RIGHT_BUMPER, PUT, START, BACK, BOOST, LEFT_IN, RIGHT_IN, PADS };

/** What the app has set. */
struct Wish {
  bool on = false, inside = true, points = true, standard = false, invert = true, plugged = false;
  int loud = 100;
  std::array<float, 4> dials{4.5f, 4.5f, 125, 1};
  std::array<float, PADS> pad{0, 0, -1, 0, 0, -1, 0, 0, 0, 0, 0, 0, 0, 0};
  bool put = false, up = false; int power = 0; std::array<int, 2> lights{};       // pressed since the last picture
  std::optional<std::array<float, 4>> place;     // put it there: x, y, z, heading
  bool settle = true;                             // another view: its camera need not get used to the light first
  /** Seen from behind, in the simple controls, the right stick up and down tilts the view. */
  bool tilts() const { return !inside && !standard; }
  /** Right trigger, or right stick up. */
  bool goesUp() const { return plugged && (pad[RIGHT_TRIGGER] > -0.8f || (!tilts() && pad[RIGHT_Y] < -0.4f && -pad[RIGHT_Y] > std::abs(pad[RIGHT_X]))); }
};

/** An open place on the floor near a spot, at the height it stands at. */
std::optional<Vec3> floorNear(const engine::Solid& solid, const Kind& kind, Vec3 from, Vec3 size) {
  for (const float room : kind.needs) for (int k = 0; k < 500; k++) {
    const float far = 0.14f * std::sqrt(static_cast<float>(k)), a = static_cast<float>(k) * 2.4f, x = from.x + far * std::cos(a), y = from.y + far * std::sin(a);
    if (std::abs(x) > size.x / 2 - room || std::abs(y) > size.y / 2 - room) continue;
    float low = 1, high = -1;
    for (const auto& [p, q] : {std::pair{0, 0}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}}) {
      const float under = 0.1f - solid.free({x + static_cast<float>(p) * kind.feet[0], y + static_cast<float>(q) * kind.feet[1], 0.1f}, {0, 0, -1}, 0.2f);
      low = std::min(low, under); high = std::max(high, under);
    }
    if (high > 0.025f || low < -0.01f || high - low > 0.004f) continue;
    // Nothing beside it, and nothing over it to fly into.
    bool free = solid.free({x, y, 0.06f}, {0, 0, 1}, 1.4f) >= 1.4f;
    for (const float z : {0.05f, 0.12f, 0.2f}) if (z <= kind.tall) for (int n = 0; free && n < 16; n++) free = solid.free({x, y, z}, {std::cos(static_cast<float>(n) * PI / 8), std::sin(static_cast<float>(n) * PI / 8), 0}, room) >= room;
    if (free) return Vec3{x, y, high + kind.standsAt};
  }
  return std::nullopt;
}
/** The way with the most to see from there. */
float openWay(const engine::Solid& solid, const Kind& kind, Vec3 at) {
  float best = -1, way = 0;
  for (int n = 0; n < 24; n++) {
    const float a = static_cast<float>(n) * PI / 12; float far = 0;
    for (const float off : {-0.15f, 0.0f, 0.15f}) for (const float z : {std::max(kind.standsAt * 1.2f, 0.06f), 0.5f}) far += solid.free({at.x, at.y, z}, {std::cos(a + off), std::sin(a + off), 0}, 8);
    if (far > best) { best = far; way = a; }
  }
  return way;
}

constexpr int SHEETS = 16;                         // of the map: 262,144 points
constexpr std::size_t SELDOM = 16;                 // pictures between two times that what lies still is looked at
/** Whether everything lying about still gets the light it got then. */
bool steady(const engine::LightNow& a, const engine::LightNow& b) {
  const auto near = [](float x, float y) { return std::abs(x - y) <= 0.02f * std::max(std::abs(x), std::abs(y)); };
  const auto both = [&](Vec3 x, Vec3 y) { return near(x.x, y.x) && near(x.y, y.y) && near(x.z, y.z); };
  for (std::size_t k = 0; k < engine::CHANNELS; k++) if (!both(a.day[k], b.day[k]) || !both(a.bulbs[k], b.bulbs[k])) return false;
  return both(a.skyOut, b.skyOut) && near(a.lampOut, b.lampOut);
}

}  // namespace

class Visit final : public engine::Guest {
public:
  Visit(engine_told told, const char* drone) : kind(drone) { wish.dials[FLYING_ZOOM] = kind.zoom; state.volts = kind.restVolts.back(); state.zoom = kind.zoom; view = engine_view_start_with(told, this); }
  ~Visit() override { engine_view_end(view); }

  template <typename Do> void change(Do&& make) { const std::lock_guard held(lock); make(wish); }

  const Kind kind;
  engine_view* view = nullptr;
  std::mutex lock;                                // for the next two
  Wish wish;
  flying_state state{0, 0, 0, 1, 0, 1, 1, 0, 1, {}, 0};

  void opened(const Place& place) override {
    in.emplace(place);
    here = {};
    const StoredRoom& room = place.room.about();
    const Craft craft = craftOf(place.window, kind, paints ? *paints : paints.emplace(paintsOf(place.window, kind)), room, movers);
    glow = craft.glow;
    for (const std::size_t shape : craft.parts) movers.all.push_back({shape, {}, {}, {}, {}, false});
    for (std::size_t k = 0; k < room.loose.size(); k++) {
      const StoredRoom::Loose& one = room.loose[k];
      movers.all.push_back({movers.shape(place.window, room, room.loadLoose(k)), one.at, one.turn, {}, {}, false});
    }
    movers.all.push_back({craft.lens, {}, {}, {}, {}, false});       // the last
    movers.all.back().beams = false;
    place.room.also(movers.materials());
    place.look.things(&movers);
    lens = std::make_unique<Lens>(place.window, kind);
    if (kind.scanner.points > 0) cloud = std::make_unique<engine::Cloud>(place.window, kind.scanner.cell, SHEETS);
  }

  void relit() override { if (here.around) here.around->again(); }
  void closing() override {
    if (here.flight) last = {in->room.about().points, here.flight->now};
    here.scan.reset();                            // it looks at the solid world
    here = {}; movers = {}; cloud.reset(); lens.reset(); in.reset();
    const std::lock_guard held(lock);
    state.there = 0;
  }

  Seen frame(float seconds, const engine::Input& input, int across, int down) override {
    Wish now;
    {
      const std::lock_guard held(lock);
      now = wish;
      wish.put = wish.up = wish.settle = false; wish.power = 0; wish.lights = {};
    }
    if (here.scan) here.scan->wait();
    if (!here.flight && !arrive()) { in->light.plainly(false); return {}; }
    Flight& flight = *here.flight;
    if (now.on && now.place) {
      const Vec3 at{(*now.place)[0], (*now.place)[1], (*now.place)[2]};
      here.solid->want(at);
      if (!here.solid->ready(at, 3.4f)) return {};             // what is around it there is still coming in: again with the next picture
      flight.place(at, (*now.place)[3]); chase.reset(); moved = anew = true;
      const std::lock_guard held(lock);
      if (wish.place == now.place) wish.place.reset();
    }
    const bool plays = now.on;
    if (plays) play(now, input, seconds);
    else if (playing) { if (sound) sound->quiet(); flight.rpm = {}; }
    if (plays != playing) { chase.reset(); around = {0, 0}; moved = anew = true; }
    playing = plays;
    in->light.plainly(plays && now.inside);
    in->light.besides((flight.lit[0] + flight.lit[1]) * LAMP_AROUND);
    show_(seconds);
    if (here.scan) {
      if (now.put || anew) here.scan->anew();     // it is somewhere else: another map
      cloud->send();
      cloud->from = flight.now.at;
      movers.cloud = plays && now.points && !now.inside ? cloud.get() : nullptr;
    }
    anew = false;

    Seen seen;
    seen.changed = plays || moved || !lightThere;
    if (plays && now.inside) {
      seen.eye = Lens::eye(kind, flight.now.at, flight.now.turn); seen.width = Lens::wide(kind); seen.height = Lens::high(kind);
      seen.after = [this, seconds, across, down, settle = now.settle, points = now.points](engine::Frame& picture, Texture light, float) { 
        const Flight& its = *here.flight;
        Lens::Now is{its.w, (its.rpm[0] + its.rpm[1] + its.rpm[2] + its.rpm[3]) / 4, here.moment, seconds, settle};
        if (points) is.cloud = cloud.get();
        return lens->develop(picture, light, across, down, is, its.now.at, its.now.turn); };
    } else if (plays) seen.eye = behind(now, seconds, static_cast<float>(across) / static_cast<float>(down));
    if (plays && sound) hear(now, seen.eye->at);
    if (plays && here.scan) here.scan->go(flight.now, flight.body, seconds);        // while the picture is drawn
    const std::lock_guard held(lock);
    state = {1, flight.on, flight.crashed, flight.landed, flight.flown, flight.now.turn[8] > 0.5f, flight.charge, flight.volts, wish.dials[FLYING_ZOOM], {flight.now.at.x, flight.now.at.y, flight.now.at.z}, flight.heading()};
    moved = false;
    return seen;
  }

private:
  // ---- the room ---------------------------------------------------------------------------------------------------------
  /** Everything that lives in one room. */
  struct Here {
    std::unique_ptr<engine::Solid> solid; std::unique_ptr<Things> things; std::unique_ptr<engine::Around> around; std::unique_ptr<Flight> flight; std::unique_ptr<Scan> scan;
    std::vector<engine::Around::Seen> sees;       // of the drone, and then each thing
    engine::Sides light{}, falls{}; bool lit = false;            // what falls on the drone, and what it goes towards
    engine::LightNow then{}; std::size_t frames = 0;             // the light when all was last looked at
    std::size_t turn = 0; float moment = 0, left = 0; int ticks = 0;
  } here;
  std::optional<Place> in;
  Movers movers;
  struct { std::string room; engine::Moving now; } last;            // where it was, for when the same room comes again

  /** Stands the drone on the floor, switched off, once what is around it is there. In a room with no space it starts in the air. */
  bool arrive() {
    const StoredRoom& room = in->room.about();
    if (!here.solid) {
      if (!in->room.state().rough) return false;                    // what is seen comes first
      here.solid = std::make_unique<engine::Solid>(room);
    }
    here.solid->want(room.left);
    if (!here.solid->ready(room.left, 3.4f)) return false;
    const engine::Solid& solid = *here.solid;
    const auto spot = floorNear(solid, kind, room.left, room.size);
    here.around = std::make_unique<engine::Around>(room, solid, in->light);
    here.flight = std::make_unique<Flight>(kind, *here.solid, spot.value_or(room.left), openWay(solid, kind, spot.value_or(room.left)));
    here.things = std::make_unique<Things>(room, *here.solid);
    if (last.room == room.points) { last.now.speed = last.now.spin = {}; here.solid->put(here.flight->body, last.now); here.flight->now = last.now; }
    if (cloud) here.scan = std::make_unique<Scan>(kind, solid, *cloud);
    anew = true;
    here.sees.resize(1 + here.things->many());
    moved = true; lightThere = false;
    return true;
  }

  // ---- playing ----------------------------------------------------------------------------------------------------------
  Stick stickOf(const Wish& now) const {
    const auto& pad = now.pad;
    const float bumpers = now.inside ? pad[LEFT_BUMPER] - pad[RIGHT_BUMPER] : 0;            // seen from behind they zoom
    const auto pulled = [](float one) { return std::max(0.0f, (one + 1) / 2 - 0.04f) / 0.96f; };
    Stick made{pad[BOOST] > 0, now.dials[FLYING_SPEED], now.dials[FLYING_STRAFE], degrees(now.dials[FLYING_TURNING])};
    if (now.standard) {                           // as on most drones: left stick height and turning, right stick flying
      const Two go = eased(pad[RIGHT_X], -pad[RIGHT_Y]);
      const float pace = (0.6f + 0.4f * pulled(pad[RIGHT_TRIGGER])) * (1 - 0.65f * pulled(pad[LEFT_TRIGGER]));       // the right trigger gives the rest of the top speed
      made.right = go.x * pace; made.ahead = go.y * pace;
      made.climb = eased(0, -pad[LEFT_Y]).y; made.turn = std::clamp(bumpers - eased(pad[LEFT_X], 0).x, -1.0f, 1.0f);
      return made;
    }
    // The left stick leans it, for as long as it is held; let go and it levels out and stops.
    const Two lean = eased(pad[LEFT_X], -pad[LEFT_Y]);
    made.leanRight = lean.x; made.leanAhead = lean.y;
    made.climb = std::clamp(pulled(pad[RIGHT_TRIGGER]) - pulled(pad[LEFT_TRIGGER]) + (now.tilts() ? 0 : eased(0, -pad[RIGHT_Y]).y), -1.0f, 1.0f);
    made.turn = std::clamp(bumpers - eased(pad[RIGHT_X], 0).x, -1.0f, 1.0f);
    return made;
  }

  void play(const Wish& now, const engine::Input& input, float seconds) {
    Flight& flight = *here.flight; engine::Solid& solid = *here.solid;
    if (!sound && !silent) try { sound = std::make_unique<Sound>(kind); } catch (const std::exception& problem) { silent = true; std::fprintf(stderr, "The drone can't be heard: %s\n", problem.what()); }
    if (now.put) { flight.reset(); chase.reset(); around = {0, 0}; }
    for (int k = 0; k < now.power; k++) power();
    if (now.up && !now.standard && !flight.on) power();             // going up also switches it on; still held after a crash it does not
    for (std::size_t k = 0; k < 2; k++) if (now.lights[k] % 2) flight.light(k);

    solid.want(flight.now.at);
    here.moment += seconds;
    // Not into what is still coming in.
    if (solid.ready(flight.now.at, 0.4f + (length(flight.now.speed) + 1) * seconds)) {
      const Stick stick = stickOf(now);
      flight.begin();
      const Wind wind(flight, solid, here.moment);
      for (here.left += seconds; here.left >= TICK; here.left -= TICK) {
        flight.push(stick);
        here.things->blow(wind, flight.now.at, here.ticks++ % 4 == 0);
        solid.step(TICK);
        flight.felt();
      }
      flight.end(seconds);
      const Vec3 most = in->room.about().reach; engine::Moving at = flight.now;
      at.at = {std::clamp(at.at.x, kind.edge[0] - most.x, most.x - kind.edge[0]), std::clamp(at.at.y, kind.edge[0] - most.y, most.y - kind.edge[0]), std::min(at.at.z, most.z - kind.edge[1])};
      if (length(at.at - flight.now.at) > 1e-4f) { solid.put(flight.body, at); flight.now = at; }
      here.things->end(wind, flight.pressed, seconds);
    }
    movers.moved = moved = true;

    if (input.look) { around.x -= input.mouseRight * 0.004f; around.y = std::clamp(around.y - input.mouseDown * 0.004f, -1.1f, 1.4f); }      // the right button still looks around: around the drone
    grabbed = input.look;
    const auto& pad = now.pad;
    if (!flight.on && !now.inside && now.plugged) {                 // switched off, both sticks look around it
      const Two a = eased(pad[LEFT_X], -pad[LEFT_Y]), b = eased(pad[RIGHT_X], now.invert ? pad[RIGHT_Y] : -pad[RIGHT_Y]);
      const float off = around.x - (a.x + b.x) * 2.4f * seconds;
      around = {std::atan2(std::sin(off), std::cos(off)), std::clamp(around.y + (a.y + b.y) * 1.4f * seconds, -1.1f, 0.5f)};
    } else if (now.tilts() && std::abs(pad[RIGHT_Y]) > std::abs(pad[RIGHT_X])) {            // flying: up and down only, and not while turning
      const float tilt = eased(0, now.invert ? pad[RIGHT_Y] : -pad[RIGHT_Y]).y;
      if (tilt != 0) around.y = std::clamp(around.y + tilt * 1.4f * seconds, -1.1f, 0.5f);
    }
    if (const float push = now.inside ? 0 : pad[LEFT_BUMPER] - pad[RIGHT_BUMPER]; push != 0) {            // the right bumper: nearer, the left one: further
      const std::lock_guard keeps(lock);
      float& zoom = wish.dials[FLYING_ZOOM]; const float before = zoom;
      zoom = std::clamp(zoom * std::exp(push * 1.6f * seconds), kind.zooms[0], kind.zooms[1]);
      if (chase) chase->far *= zoom / before;
    }
  }

  void power() {
    const bool before = here.flight->on;
    here.flight->power();
    if (here.flight->on != before && sound) sound->power(here.flight->on);
  }

  void hear(const Wish& now, Vec3 ear) {
    const Flight& flight = *here.flight;
    const Vec3 to = flight.now.at - ear; const float far = std::max(length(to), 0.01f);
    std::array<float, 4> sides{};
    for (std::size_t k = 0; k < 4; k++) {
      const Vec3 one = to + outOf(flight.now.turn, kind.motor(k));
      sides[k] = now.inside ? -MOTORS[k][1] * 0.4f : std::clamp((std::sin(camera.yaw) * one.x - std::cos(camera.yaw) * one.y) / far, -1.0f, 1.0f) * 0.8f;
    }
    float hard = 0; bool blade = false;
    for (const Hit& one : flight.hits) { hard = std::max(hard, one.speed); blade = blade || one.prop; }
    const Sound::Heard heard{0, now.inside ? 1 : std::min(1.0f, kind.loud / far), sides, flight.rpm, length(flight.now.speed), flight.slide, hard, blade};
    sound->frame({&heard, 1}, static_cast<float>(now.loud) / 100);
  }

  // ---- how it is seen ---------------------------------------------------------------------------------------------------
  /** Puts everything where it is now, in the light there. */
  void show_(float seconds) {
    const Flight& flight = *here.flight; const Turn& r = flight.now.turn;
    // What falls on it changes slowly: every other time a third of all ways is looked at anew.
    // What stands still in steady light is looked at now and then, each in its turn.
    const engine::LightNow& now_ = in->light.now();
    const bool other = !steady(now_, here.then);
    if (other) here.then = now_;
    here.frames++;
    const auto due = [&](std::size_t k) { return here.frames % SELDOM == k % SELDOM; };
    const bool looks = playing && here.frames % 2;
    if (looks || here.sees[0].met.empty() || due(0)) here.around->look(here.sees[0], flight.now.at, playing ? 3 : 1);
    if (looks || other || !here.lit || due(0)) here.falls = here.around->light(here.sees[0], flight.now.at);
    const engine::Sides& light = here.falls;
    const float part = here.lit && !in->light.now().turning ? soon(seconds, 6) : 1;
    Vec3 mean;
    for (std::size_t k = 0; k < 6; k++) { here.light[k] = here.light[k] + (light[k] - here.light[k]) * part; mean = mean + here.light[k] * (1.0f / 6); }
    here.lit = true;
    const Movers::Place mirrors = here.around->place(here.sees[0], flight.now.at);

    movers.sways = here.things->swinging();
    movers.marks.clear(); movers.beams.clear(); movers.dark.clear();
    for (std::size_t k = 0; k < 9; k++) {
      Movers::One& one = movers.all[k];
      one.light = here.light; one.place = mirrors; one.shown = true;
      if (!k) { one.at = flight.now.at; one.turn = r; continue; }
      // Below some speed the blades are drawn, above it their blur.
      const std::size_t m = (k - 1) % 4; const Turn spun = about(flight.angle[m]);
      const Vec3 middle = kind.motor(m);
      one.turn = times(r, spun); one.at = flight.now.at + outOf(r, middle - outOf(spun, middle));
      const float fast = smooth(900, 2200, flight.rpm[m]);
      if (k > 4) { one.shown = fast < 0.6f; continue; }
      blur[m] = std::fmod(blur[m] + SPINS[m] * seconds * 2.5f, 2 * PI);
      if (fast > 0) movers.marks.push_back({flight.now.at + outOf(r, {middle.x, middle.y, kind.bladesAt}), outOf(r, {kind.blade, 0, 0}), outOf(r, {0, kind.blade, 0}), mean, Movers::Kind::Spins, blur[m], fast});
    }
    darken(movers, kind, flight.now.at, r);
    Movers::One& lens_ = movers.all.back();
    lens_.at = flight.now.at; lens_.turn = r; lens_.light = here.light; lens_.place = mirrors; lens_.shown = flight.lit[1] > 0.001f;
    fill(movers, glow, flight.lit[1], in->light.now().exposure);

    shine(movers, kind, flight.now.at, r, flight.lit, in->light.now().exposure, &movers.beams);

    // Loose things: those that moved look around them anew, now and then.
    lightThere = true;
    const Vec3 eye = camera.at; std::vector<std::pair<float, Movers::Ball>> near;
    int fresh = 0;
    for (std::size_t k = 0; k < here.things->many(); k++) {
      Movers::One& one = movers.all[9 + k];
      const engine::Moving now = here.things->where(k);
      if (now.awake || !one.shown) { one.at = now.at; one.turn = now.turn; }
      const Vec3 from = now.at + Vec3{0, 0, std::min(here.things->thick(k), 0.03f)};
      engine::Around::Seen& sees = here.sees[1 + k];
      if (sees.met.empty()) { if (fresh++ < 3) here.around->look(sees, from); else lightThere = false; }
      else if (now.awake || due(k)) here.around->look(sees, from, now.awake ? 6 : 1);
      else if (one.shown && !other) { if (!here.things->flat(k)) near.push_back({length(now.at - eye), {now.at, here.things->thick(k)}}); continue; }
      if (sees.met.empty()) continue;             // it appears once it has light: some hundredths of a second
      one.light = here.around->light(sees, from); one.shown = true;
      one.place = here.around->place(sees, from);
      if (!here.things->flat(k)) near.push_back({length(now.at - eye), {now.at, here.things->thick(k)}});
    }
    if (fresh) movers.moved = true;
    std::sort(near.begin(), near.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    for (const auto& one : near) if (movers.dark.size() < Movers::DARK) movers.dark.push_back(one.second);
  }

  /** Behind the drone and a little above, nearer when something is in the way. */
  Eye behind(const Wish& now, float seconds, float shape) {
    const Flight& flight = *here.flight; const Vec3 p = flight.now.at;
    const float zoom = now.dials[FLYING_ZOOM];
    if (!chase) chase = {p, flight.heading(), zoom};
    const float off = flight.heading() - chase->yaw;
    if (!flight.crashed) chase->yaw += std::atan2(std::sin(off), std::cos(off)) * soon(seconds, 5);
    chase->spot = chase->spot + (p - chase->spot) * soon(seconds, 12);
    if (!grabbed && flight.on) around.x *= 1 - soon(seconds, 3);       // back behind it, at the height that was chosen
    camera.yaw = chase->yaw + around.x; camera.pitch = std::clamp(-0.26f + around.y, -1.4f, 1.2f);
    const Vec3 back = camera.ahead() * -1, side = camera.right();
    float free = zoom;
    for (const auto& [a, b] : {std::pair{0.0f, 0.0f}, {1.0f, 0.0f}, {-1.0f, 0.0f}, {0.0f, 1.0f}, {0.0f, -1.0f}}) {
      const Vec3 to = back * (zoom + 0.02f) + side * (a * kind.beside[0]) + Vec3{0, 0, b * kind.beside[1]}; const float far = length(to);
      free = std::min(free, here.solid->free(p, to * (1 / far), far) - 0.045f);
    }
    free = std::max(free, kind.nearest);
    chase->far = free < chase->far ? free : chase->far + (free - chase->far) * soon(seconds, 3);
    camera.at = (free < std::min(kind.tight, zoom - 0.02f) ? p : chase->spot) + back * chase->far;       // in a tight spot, right behind it
    camera.at.z = std::max(camera.at.z, 0.05f);
    return camera.eye(shape);
  }

  std::optional<Paints> paints;
  int glow = 0;                                   // the look of its lens while that is lit
  bool playing = false, moved = false, anew = false, grabbed = false, lightThere = false;
  engine::Camera camera;
  struct Chase { Vec3 spot; float yaw, far; };
  std::optional<Chase> chase; Two around{0, 0};
  std::array<float, 4> blur{};
  std::unique_ptr<Sound> sound; bool silent = false;
  std::unique_ptr<Lens> lens; std::unique_ptr<engine::Cloud> cloud;
};

}  // namespace drone

struct flying { flying(engine_told told, const char* drone) : visit(told, drone) {} drone::Visit visit; };

flying* flying_start(engine_told told, const char* drone) { return new flying(told, drone); }
void flying_end(flying* it) { delete it; }
engine_view* flying_view(flying* it) { return it->visit.view; }
void flying_play(flying* it, int on) { it->visit.change([&](auto& wish) { wish.on = on; wish.settle = true; wish.up = false; wish.power = 0; }); }
void flying_inside(flying* it, int on) { it->visit.change([&](auto& wish) { wish.inside = on; wish.settle = true; }); }
void flying_points(flying* it, int on) { it->visit.change([&](auto& wish) { wish.points = on; }); }
void flying_standard(flying* it, int on) { it->visit.change([&](auto& wish) { wish.standard = on; }); }
void flying_invert(flying* it, int on) { it->visit.change([&](auto& wish) { wish.invert = on; }); }
void flying_loud(flying* it, int much) { it->visit.change([&](auto& wish) { wish.loud = std::clamp(much, 0, 100); }); }
void flying_dial(flying* it, int which, float value) {
  const auto& zooms = it->visit.kind.zooms; const float LOW[4] = {0.5f, 0.5f, 30, zooms[0]}, HIGH[4] = {6, 6, 360, zooms[1]};
  if (which >= 0 && which < 4) it->visit.change([&](auto& wish) { wish.dials[static_cast<std::size_t>(which)] = std::clamp(value, LOW[which], HIGH[which]); });
}
void flying_pad(flying* it, const float* now) {
  it->visit.change([&](auto& wish) {
    const drone::Wish before = wish;
    wish.plugged = now != nullptr; wish.pad = drone::Wish{}.pad;
    if (now) std::copy(now, now + drone::PADS, wish.pad.begin());
    const auto fresh = [&](std::size_t k) { return wish.pad[k] > 0 && before.pad[k] <= 0; };
    if (!wish.on) return;
    if (fresh(drone::PUT)) wish.put = true;
    if (fresh(drone::START)) wish.power++;
    if (fresh(drone::LEFT_IN)) wish.lights[0]++;
    if (fresh(drone::RIGHT_IN)) wish.lights[1]++;
    if (wish.goesUp() && !before.goesUp()) wish.up = true;
  });
}
void flying_place(flying* it, float x, float y, float z, float heading) { it->visit.change([&](auto& wish) { wish.place = {x, y, z, heading}; wish.settle = true; }); }
void flying_power(flying* it) { it->visit.change([](auto& wish) { if (wish.on) wish.power++; }); }
void flying_now(flying* it, flying_state* now) { const std::lock_guard held(it->visit.lock); *now = it->visit.state; }
