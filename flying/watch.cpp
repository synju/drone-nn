// The trainer's preview: drones flown by the network. The app says where they and the camera are.
#include "watching.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "craft.h"
#include "embed/guest.h"
#include "engine/around.h"
#include "engine/cloud.h"
#include "engine/image.h"
#include "engine/model.h"
#include "engine/movers.h"
#include "engine/solid.h"
#include "lens.h"
#include "sound.h"

namespace drone {

using engine::Eye, engine::Movers, engine::StoredRoom, engine::Texture, engine::outOf, engine::length;

namespace {
constexpr std::size_t HEAD = 19, EACH = 24;       // numbers for all, and for each drone: see state() in worker.py
constexpr int SHEETS = 3;                         // of points: more than drone_nn/mapped.py keeps
constexpr std::size_t LOOKING = 3;                // drones that look around for their light in one picture
constexpr float SWEEPING = 45;                    // rad/s of what is seen of a propeller: any faster and it seems to stand still
constexpr float TALL = 0.57735f;                  // half the height of what is seen a metre away: 60 degrees, as in the plain view

float soon(float seconds, float rate) { return 1 - std::exp(-seconds * rate); }
float smooth(float a, float b, float x) { const float t = std::clamp((x - a) / (b - a), 0.0f, 1.0f); return t * t * (3 - 2 * t); }

/** As many clearly different colours, the same as in the plain view (colours() in worker.py). */
Vec3 colourOf(std::size_t k) {
  const auto one = [&](float off) {
    const float hue = 6 * std::fmod(0.07f + 0.618034f * static_cast<float>(k), 1.0f);
    return std::pow(0.25f + 0.75f * std::clamp(std::abs(std::fmod(hue + off, 6.0f) - 3) - 1, 0.0f, 1.0f), 2.2f);
  };
  return {one(0), one(4), one(2)};
}

struct Wear { std::string head, simple; bool operator==(const Wear&) const = default; };
}  // namespace

class Watch final : public engine::Guest {
public:
  Watch(engine_told tells, const char* drone) : kind(drone) { view = engine_view_start_with(tells, this); }
  ~Watch() override { engine_view_end(view); }

  template <typename Do> void change(Do&& make) { const std::lock_guard held(lock); make(); }

  const Kind kind;
  engine_view* view = nullptr;
  std::mutex lock;                                // for the next five
  std::vector<float> told; bool fresh = false;
  std::array<std::optional<Vec3>, 8> dyes;         // as in Movers
  Wear wear;
  struct { std::vector<float> all; float cell = 0; bool fresh = false; } points;

  void opened(const Place& place) override {
    in.emplace(place);
    here = {};
    craft = craftOf(place.window, kind, paints ? *paints : paints.emplace(paintsOf(place.window, kind)), place.room.about(), movers, true);
    place.room.also(movers.materials());
    place.look.things(&movers);
    lens = std::make_unique<Lens>(place.window, kind);
    if (kind.scanner.points > 0) cloud = std::make_unique<engine::Cloud>(place.window, 0.0f, SHEETS);
    { const std::lock_guard held(lock); points.fresh = true; }
    worn.clear();
    inside = false;
  }

  void relit() override { if (here.around) here.around->again(); }
  void closing() override { here = {}; movers = {}; cloud.reset(); lens.reset(); worn.clear(); in.reset(); }

  Seen frame(float seconds, const engine::Input&, int across, int down) override {
    Wear wears; bool newer;
    {
      const std::lock_guard held(lock);
      now = told; newer = fresh; fresh = false; wears = wear;
      movers.dyes = dyes;
      if (cloud && points.fresh) {
        cloud->clear(); cloud->covers = points.cell;
        for (std::size_t k = 0; k + 2 < points.all.size(); k += 3) cloud->add({points.all[k], points.all[k + 1], points.all[k + 2]});
        cloud->send();
        points.fresh = false; newer = true;
      }
    }
    const std::size_t many = now.size() > HEAD ? static_cast<std::size_t>(now[3]) : 0;
    if (!many || now.size() < HEAD + many * EACH) return {};
    if (!here.solid && in->room.state().rough) {                    // what is seen comes first
      here.solid = std::make_unique<engine::Solid>(in->room.about());
      here.around = std::make_unique<engine::Around>(in->room.about(), *here.solid, in->light);
    }
    if (here.drones.size() != many) { here.drones.assign(many, {}); here.next = 0; }
    const float turning = now[10] > 0 ? 0 : seconds;                // paused: the blades stop too
    here.moment += turning;
    in->light.told(now[13], now[14], now[12] - now[13]);

    const bool settle = inside != (now[0] > 0) || !newerBefore;
    inside = now[0] > 0; newerBefore = true;
    in->light.plainly(inside);
    const engine::Moving first = placeOf(0);
    camera.at = {now[4], now[5], now[6]}; camera.yaw = now[7]; camera.pitch = now[8];
    Eye eye = camera.eye(static_cast<float>(across) / static_cast<float>(down));
    const float larger = TALL / camera.tall(static_cast<float>(across) / static_cast<float>(down));
    eye.right = eye.right * larger; eye.up = eye.up * larger;
    if (inside) eye = Lens::eye(kind, first.at, first.turn);

    spinning(first, seconds);
    lightThem(first.at, seconds);
    if (cloud) { cloud->from = first.at; movers.cloud = inside ? nullptr : cloud.get(); }
    show_(eye, headOf(wears), turning);
    in->light.besides(inside ? (now[HEAD + 22] + now[HEAD + 23]) * LAMP_AROUND : here.near);

    Seen seen;
    seen.changed = newer || turning > 0;
    seen.eye = eye;
    if (inside) {
      seen.width = Lens::wide(kind); seen.height = Lens::high(kind);
      seen.after = [this, seconds, across, down, settle, first](engine::Frame& picture, Texture light, float) {
        const float* its = &now[HEAD];
        Lens::Now is{w, (its[12] + its[13] + its[14] + its[15]) / 4 * kind.hoverRpm(), here.moment, seconds, settle};
        // The network sees the lines and the dot too, for the spot after its target. The ring round the target is only for us.
        is.cloud = cloud.get();
        is.lines = now[15];
        if (now[1] > 0) is.dot = Vec3{now[16], now[17], now[18]};
        if (now[1] > 0 && now[11] <= 0) is.ring = Vec3{its[16], its[17], its[18]};
        return lens->develop(picture, light, across, down, is, first.at, first.turn);
      };
    }
    return seen;
  }

private:
  struct One {
    engine::Around::Seen sees; engine::Sides light{}, falls{}; bool lit = false; Vec3 at;      // at: where it last looked around
    std::array<float, 4> angle{0, 1, 2, 3}; std::array<float, 4> blur{};
  };
  struct Here {
    std::unique_ptr<engine::Solid> solid; std::unique_ptr<engine::Around> around;
    std::vector<One> drones; std::size_t next = 0;
    float moment = 0, near = 0;
  } here;
  struct Head { std::size_t full = 0, simple = 0; int look = 0; };

  engine::Moving placeOf(std::size_t k) const {
    const float* one = &now[HEAD + k * EACH];
    engine::Moving is; is.at = {one[0], one[1], one[2]};
    std::copy(one + 3, one + 12, is.turn.begin());
    return is;
  }

  /** How fast the first one turns, for what its camera smears. */
  void spinning(const engine::Moving& first, float seconds) {
    if (!was || length(first.at - was->at) > 0.3f) w = {};
    else {
      const Turn& a = was->turn; const Turn& b = first.turn;
      const auto turned = [&](std::size_t i, std::size_t j) { float sum = 0; for (std::size_t k = 0; k < 3; k++) sum += a[3 * k + i] * b[3 * k + j]; return sum; };
      const auto one = [&](float v) { return std::clamp(v / 2 / std::max(seconds, 0.004f), -20.0f, 20.0f); };
      w = w + (Vec3{one(turned(2, 1) - turned(1, 2)), one(turned(0, 2) - turned(2, 0)), one(turned(1, 0) - turned(0, 1))} - w) * 0.4f;
    }
    was = first;
  }

  /** What falls on them: a few look around in every picture, the first one always. */
  void lightThem(Vec3 first, float seconds) {
    if (!here.solid) return;
    here.solid->want(first);
    const auto look = [&](std::size_t k) {
      One& one = here.drones[k]; const Vec3 at = placeOf(k).at;
      if (!here.solid->ready(at, 1)) return;
      const bool anew = !one.lit || length(at - one.at) > 0.3f;
      here.around->look(one.sees, at, anew ? 1 : 4);
      one.falls = here.around->light(one.sees, at); one.at = at;
      if (anew) one.light = one.falls;
      one.lit = true;
    };
    look(0);
    for (std::size_t n = 0; n < std::min(LOOKING, here.drones.size() - 1); n++) { here.next = here.next + 1 < here.drones.size() ? here.next + 1 : 1; look(here.next); }
    const float part = in->light.now().turning ? 1 : soon(seconds, 8);
    for (One& one : here.drones) for (std::size_t i = 0; i < 6; i++) one.light[i] = one.light[i] + (one.falls[i] - one.light[i]) * part;
  }

  /** The shapes of a head; kept as long as the room is. */
  const Head* headOf(const Wear& wears) {
    if (wears.head.empty()) return nullptr;
    const auto [at, anew] = worn.try_emplace(wears.head);
    if (!anew) return at->second ? &*at->second : nullptr;
    try {
      const engine::Model full = engine::readModel(wears.head), simple = engine::readModel(wears.simple);
      Movers::Own look; look.surface = engine::Surface::Worn;
      for (std::size_t k = 0; k < 3; k++) {
        const engine::Image image = engine::readImage(wears.head, full.pictures[k], 1024, engine::Keep::Four);
        look.pictures[k] = in->window.texture({.width = image.width, .height = image.height, .dots = k < 2 ? engine::Dots::Screen : engine::Dots::Plain, .levels = 0});
        in->window.fill(look.pictures[k], image.dots.data(), image.dots.size(), 0, 0, true);
      }
      Movers::Own clear; clear.surface = engine::Surface::Glass; clear.paint.tint = {0.95f, 0.97f, 1}; clear.paint.dirt = 0.15f; clear.paint.rough = 0; clear.pictures = look.pictures;
      const int solid = movers.look(look), glass = movers.look(clear);
      const auto shape = [&](const engine::Model& from) {
        StoredRoom::Chunk made;
        const auto add = [&](const engine::Model::Shape& part, int material) {
          if (part.triangles.empty()) return;
          const std::uint32_t corners = static_cast<std::uint32_t>(made.corners.size()), start = static_cast<std::uint32_t>(made.triangles.size());
          for (engine::Corner one : part.corners) { one.x *= kind.larger; one.y *= kind.larger; one.z = one.z * kind.larger + kind.seat; made.corners.push_back(one); }
          for (const std::uint32_t one : part.triangles) made.triangles.push_back(corners + one);
          made.parts.push_back({material, start, static_cast<std::uint32_t>(part.triangles.size())});
        };
        add(from.solid, solid);
        made.solid = made.dark = static_cast<std::uint32_t>(made.triangles.size());
        add(from.glass, glass);
        return movers.shape(in->window, in->room.about(), made);
      };
      at->second = Head{shape(full), shape(simple), solid};
    } catch (const std::exception& problem) { std::fprintf(stderr, "The head can't be shown: %s\n", problem.what()); }
    return at->second ? &*at->second : nullptr;
  }

  void show_(const Eye& eye, const Head* head, float turning) {
    const std::size_t many = here.drones.size();
    movers.all.clear(); movers.marks.clear(); movers.beams.clear(); movers.spots.clear(); movers.dark.clear();
    const float exposure = std::max(in->light.now().exposure, 1e-6f);
    if (head) movers.own[static_cast<std::size_t>(-1 - head->look)].paint.glow = 2.6f / exposure;
    std::vector<std::pair<float, std::size_t>> near;
    here.near = 0;
    for (std::size_t k = 0; k < many; k++) {
      const engine::Moving is = placeOf(k); const Turn& r = is.turn; const float* its = &now[HEAD + k * EACH]; One& one = here.drones[k];
      const float far = length(is.at - eye.at); const bool simple = far > kind.far;
      near.push_back({far, k});
      if (!one.lit) continue;                     // it appears once it has light: some tenths of a second
      const Movers::Place mirrors = here.around->place(one.sees, is.at);
      Vec3 mean;
      for (const Vec3& side : one.light) mean = mean + side * (1.0f / 6);
      const auto put = [&](std::size_t shape, Vec3 at, const Turn& turn) { movers.all.push_back({shape, at, turn, one.light, mirrors}); };
      put(simple ? craft.simple : craft.parts[0], is.at, r);
      if (head) put(simple ? head->simple : head->full, is.at, r);
      if (!simple && its[23] > 0.001f) { put(craft.lens, is.at, r); movers.all.back().beams = false; fill(movers, craft.glow, its[23], exposure); }
      const std::optional<Vec3>& dye = movers.dyes[kind.propellers];
      const Vec3 glow = many > 1 ? mean * colourOf(k) * 5.3f : dye ? mean * *dye * 5.3f : mean;      // with many, they carry the colour that tells drones apart
      for (std::size_t m = 0; m < 4; m++) {
        const float rpm = its[12 + m] * kind.hoverRpm(), fast = many > 1 ? (its[12 + m] > 0 ? 1.0f : 0.0f) : smooth(900, 2200, rpm);
        const Vec3 middle = kind.motor(m);
        one.angle[m] = std::fmod(one.angle[m] + SPINS[m] * rpm * turning * PI / 30, 2 * PI);
        one.blur[m] = std::fmod(one.blur[m] + SPINS[m] * SWEEPING * turning, 2 * PI);
        if (fast < 0.6f || !simple) {             // its middle stays, with the blades until they are only a blur
          const Turn spun = about(one.angle[m]);
          put(craft.parts[m + 1], is.at + outOf(r, middle - outOf(spun, middle)), times(r, spun));
          if (fast < 0.6f) put(craft.parts[m + 5], movers.all.back().at, movers.all.back().turn);
        }
        if (fast > 0) movers.marks.push_back({is.at + outOf(r, {middle.x, middle.y, kind.bladesAt}), outOf(r, {kind.blade, 0, 0}), outOf(r, {0, kind.blade, 0}), glow, Movers::Kind::Spins, one.blur[m] + static_cast<float>(k), fast});
      }
    }
    // Close to the eye they darken what is near them, and the first lit one there casts shadows; some more just shine.
    std::sort(near.begin(), near.end());
    if (inside) { const auto own = std::find_if(near.begin(), near.end(), [](const auto& one) { return one.second == 0; }); std::rotate(near.begin(), own, own + 1); }
    bool beams = false;
    for (const auto& [far, k] : near) {
      const engine::Moving is = placeOf(k); const float* its = &now[HEAD + k * EACH];
      const std::array<float, 2> lit{its[22], its[23]};
      const bool on = lit[0] + lit[1] > 0.001f, shines = on && !beams, more = on && beams && here.solid && movers.spots.size() + 2 <= Movers::SPOTS;
      shine(movers, kind, is.at, is.turn, lit, exposure, shines ? &movers.beams : more ? &movers.spots : nullptr, more ? here.solid.get() : nullptr);
      if (shines) { beams = true; if (far < 3) here.near = (lit[0] + lit[1]) * LAMP_AROUND; }
      if (movers.dark.size() + 5 <= Movers::DARK && many <= 3) darken(movers, kind, is.at, is.turn);
      else if (movers.dark.size() < Movers::DARK) movers.dark.push_back({is.at, kind.dark[8]});
    }
    if (now[1] > 0 && !inside) targets(eye, 1.1f / exposure);
    movers.moved = true;
  }

  /** Where they are to fly, and a line to there. */
  void targets(const Eye& eye, float bright) {
    const std::size_t many = here.drones.size();
    const float ball = now[9] / 2;
    const auto mark = [&](Vec3 at, float size, Vec3 colour) {
      const Vec3 to = at - eye.at, side = eye.right * (1 / std::max(length(eye.right), 1e-6f));
      const Vec3 ahead = to * (1 / std::max(length(to), 1e-6f)), across = side - ahead * engine::dot(side, ahead), right = across * (1 / std::max(length(across), 1e-6f));
      const Vec3 up{right.y * ahead.z - right.z * ahead.y, right.z * ahead.x - right.x * ahead.z, right.x * ahead.y - right.y * ahead.x};
      movers.marks.push_back({at, right * size, up * size, colour * bright, Movers::Kind::Ball, 0, 0.85f});
    };
    for (std::size_t k = 0; k < many; k++) {
      const float* its = &now[HEAD + k * EACH];
      const Vec3 at{its[0], its[1], its[2]}, to{its[16], its[17], its[18]}, after{its[19], its[20], its[21]}, colour = many > 1 ? colourOf(k) : Vec3{1, 0.45f, 0.1f};
      mark(to, ball, colour);
      if (many == 1 && length(after - to) > 0.01f) mark(after, 0.6f * ball, {0.9f, 0.9f, 0.9f});     // none comes after a landing
      const Vec3 along = to - at, middle = (at + to) * 0.5f, off = middle - eye.at;
      Vec3 wide{along.y * off.z - along.z * off.y, along.z * off.x - along.x * off.z, along.x * off.y - along.y * off.x};
      const float size = length(wide);
      if (now[2] > 0 && size > 1e-6f) movers.marks.push_back({middle, wide * (0.002f / size), along * 0.5f, colour * bright, Movers::Kind::Rod, 0, 0.35f});
    }
  }

  std::optional<Place> in;
  Movers movers;
  Craft craft; std::optional<Paints> paints;
  std::unique_ptr<Lens> lens; std::unique_ptr<engine::Cloud> cloud;
  std::map<std::string, std::optional<Head>> worn;
  std::vector<float> now;
  std::optional<engine::Moving> was; Vec3 w;
  engine::Camera camera;
  bool inside = false, newerBefore = false;
};

}  // namespace drone

struct watching { watching(engine_told told, const char* drone) : watch(told, drone) {} drone::Watch watch; };
struct hearing { explicit hearing(const char* drone) : sound(drone::Kind(drone)) {} drone::Sound sound; };

watching* watching_start(engine_told told, const char* drone) { return new watching(told, drone); }
void watching_end(watching* it) { delete it; }
engine_view* watching_view(watching* it) { return it->watch.view; }
void watching_now(watching* it, const float* now, int many) { it->watch.change([&] { it->watch.told.assign(now, now + std::max(many, 0)); it->watch.fresh = true; }); }
void watching_points(watching* it, const float* points, int many, float cell) { it->watch.change([&] { it->watch.points.all.assign(points, points + 3 * std::max(many, 0)); it->watch.points.cell = cell; it->watch.points.fresh = true; }); }
void watching_dye(watching* it, int part, const float* colour) {
  if (part < 0 || part >= static_cast<int>(it->watch.dyes.size())) return;
  it->watch.change([&] { auto& one = it->watch.dyes[static_cast<std::size_t>(part)]; if (colour) one = engine::Vec3{colour[0], colour[1], colour[2]}; else one.reset(); it->watch.fresh = true; });
}
void watching_wear(watching* it, const char* head, const char* simple) { it->watch.change([&] { it->watch.wear = {head, simple}; it->watch.fresh = true; }); }

hearing* hearing_start(const char* drone) try { return new hearing(drone); } catch (const std::exception& problem) { std::fprintf(stderr, "The drones can't be heard: %s\n", problem.what()); return nullptr; }
void hearing_end(hearing* it) { delete it; }
void hearing_now(hearing* it, const float* drones, int many, float hum) {
  std::vector<drone::Sound::Heard> all;
  for (int k = 0; k < many; k++) {
    const float* one = drones + 13 * k;
    all.push_back({static_cast<int>(one[0]), one[1], {one[2], one[3], one[4], one[5]}, {one[6], one[7], one[8], one[9]}, one[10], one[11], one[12]});
  }
  it->sound.frame(all, hum);
}
void hearing_quiet(hearing* it) { it->sound.quiet(); }
