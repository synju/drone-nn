#include "lens.h"

#include <algorithm>
#include <cmath>
#include <span>
#include <utility>

namespace drone {

using engine::Dots, engine::Read, engine::Reads, engine::Texture, engine::outOf;

namespace {
constexpr std::uint32_t FULL[] = {
#include "shaders/full.vert.inc"
};
constexpr std::uint32_t POINTS_AT[] = {
#include "shaders/points.vert.inc"
};
constexpr std::uint32_t POINTS[] = {
#include "shaders/points.frag.inc"
};
constexpr std::uint32_t NOTHING[] = {
#include "shaders/solid.frag.inc"
};
constexpr std::uint32_t METER[] = {
#include "shaders/meter.frag.inc"
};
constexpr std::uint32_t LENS[] = {
#include "shaders/lens.frag.inc"
};
constexpr std::uint32_t SHOW[] = {
#include "shaders/show.frag.inc"
};
constexpr float LUMENS_ = 140;                    // lux for each unit of light
constexpr float FURTHER = 1.24f;                  // than what it sees is drawn for it: its lens bends that, and it is smeared; WIDE in lens.frag
}  // namespace

Lens::Lens(engine::Window& window_, const Kind& kind_) : window(window_), kind(kind_) {
  const auto pass = [&](std::span<const std::uint32_t> code, Dots dots, int textures) { return window.program(FULL, code, engine::Drawn{.dots = dots, .colourTextures = textures, .cornerValues = 0}); };
  meter = pass(METER, Dots::Number, 2); lens = pass(LENS, Dots::Plain, 2); show = pass(SHOW, Dots::Window, 1);
  for (Texture& one : meters) one = window.texture({.width = 1, .height = 1, .dots = Dots::Number, .drawn = true});
  using Corners = engine::Drawn::Corners; using Hidden = engine::Drawn::Hidden;
  covers = window.program(POINTS_AT, NOTHING, {.corners = Corners::Triangles, .hidden = Hidden::Drawn, .colour = false, .depth = true, .cornerTextures = 1, .colourValues = 0});
  dotted = window.program(POINTS_AT, POINTS, {.corners = Corners::Triangles, .over = engine::Drawn::Over::Cover, .hidden = Hidden::Kept, .depth = true, .dots = Dots::Window, .cornerTextures = 1});
  const int tall = static_cast<int>(kind.pixels);
  seen = window.texture({.width = static_cast<int>(kind.pixels * kind.wide + 0.5f), .height = tall, .dots = Dots::Plain, .drawn = true});
}

engine::Eye Lens::eye(const Kind& kind, Vec3 at, const engine::Turn& r) {
  const float half = kind.half * FURTHER;
  return {at + outOf(r, kind.eyeAt), {r[0], r[3], r[6]}, Vec3{r[1], r[4], r[7]} * (-half * kind.wide), Vec3{r[2], r[5], r[8]} * half, 0.004f};
}

Texture Lens::develop(engine::Frame& frame, Texture light, int across, int down, const Now& now, Vec3 at, const engine::Turn& r) {
  if (across_ != across || down_ != down) {
    if (across_) { window.drop(whole); window.drop(depth); }
    whole = window.texture({.width = across_ = across, .height = down_ = down, .dots = Dots::Window, .drawn = true});
    depth = window.texture({.width = across, .height = down, .dots = Dots::Depth});
  }
  const auto run = [&](engine::Program program, Texture into, std::span<const Read> from, const void* told, std::size_t size) {
    frame.draw({.colour = into}, [&](engine::Picture& picture) { picture.use(program); picture.colourTextures(0, from); picture.forColours(0, told, size); picture.draw(4); });
  };
  const float most = kind.amplify * kind.fill * LUMENS_;
  if (!metered) for (const Texture one : meters) frame.draw({.colour = one, .clear = {{1, 0, 0, 1}}}, [](engine::Picture&) {});
  const bool settle = now.settle || !metered;
  metered = true;
  for (int n = settle ? 24 : 1; n > 0; n--) {
    const std::array from{Read{light, Reads::Once}, Read{meters[0], Reads::Exact}};
    const struct { float pace, most, spare[2]; } told{settle ? 0.7f : 1 - std::exp(-now.seconds * 4), most, {}};
    run(meter, meters[1], from, &told, sizeof told);
    std::swap(meters[0], meters[1]);
  }
  const std::array from{Read{light, Reads::Once}, Read{meters[0], Reads::Exact}};
  const struct { float spin[4], time, shake, most, amplify, lens[4], noise[4], soft[2], stripes, wide, high, colour, spare[2]; } told{{-now.w.y, now.w.z, -now.w.x, 0}, std::fmod(now.moment, 10.0f), 0.0007f * std::min(1.5f, now.rpm / kind.hoverRpm()), most, kind.amplify,
    {kind.half, kind.bend, kind.read, kind.light}, {kind.full, kind.before, kind.after, 1.0f / (12 * 255 * 255)}, {kind.soft[0], kind.soft[1]}, kind.stripes, kind.wide, kind.pixels, kind.colour ? 1.0f : 0.0f, {}};
  run(lens, seen, from, &told, sizeof told);

  struct Spot { float x, y; };
  const auto spot = [&](const std::optional<Vec3>& place) -> std::optional<Spot> {      // where in the picture, from its middle to the right and down, 1 = its height
    if (!place) return {};
    const Vec3 to = *place - eye(kind, at, r).at, ahead{r[0], r[3], r[6]}, left{r[1], r[4], r[7]}, up{r[2], r[5], r[8]};
    const float far = engine::dot(to, ahead);
    if (far <= 0.02f) return {};
    const float x = -engine::dot(to, left) / far / kind.half, y = engine::dot(to, up) / far / kind.half, off = std::hypot(x, y);
    float bent = off;                             // the lens bends it inwards, see lens.frag
    for (int n = 0; n < 12; n++) bent = off / (1 + kind.bend * bent * bent);
    const float part = off > 0 ? bent / off : 1;
    return Spot{0.5f * x * part, -0.5f * y * part};
  };
  const auto ring = spot(now.ring), dot = spot(now.dot);
  const struct { float shape, ring; Spot at, dotAt; float dot, lines, wide, spare[3]; } mark{static_cast<float>(across) / static_cast<float>(down),
      ring ? 1.0f : 0.0f, ring.value_or(Spot{}), dot.value_or(Spot{}), dot ? 1.0f : 0.0f, now.lines, kind.wide, {}};
  const std::array small{Read{seen, Reads::Once}};
  run(show, whole, small, &mark, sizeof mark);
  if (now.cloud && now.cloud->many()) lay(frame, *now.cloud, at, r);
  return whole;
}

/** First how far away the map says everything is, a cube for each point, and then the points that those do not hide. */
void Lens::lay(engine::Frame& frame, const engine::Cloud& cloud, Vec3 at, const engine::Turn& r) {
  const float shape = static_cast<float>(across_) / static_cast<float>(down_);
  const int w = std::min(across_, static_cast<int>(static_cast<float>(down_) * kind.wide)), h = shape > kind.wide ? down_ : static_cast<int>(static_cast<float>(across_) / kind.wide);
  const std::array<int, 4> area{(across_ - w) / 2, (down_ - h) / 2, w, h};
  const Vec3 eye = at + outOf(r, kind.eyeAt);
  struct Four { float x, y, z, w; };
  struct { Four from, eye, ahead, right, up; float size[4]; } where{{cloud.from.x, cloud.from.y, cloud.from.z, cloud.far}, {eye.x, eye.y, eye.z, 0}, {r[0], r[3], r[6], kind.half}, {-r[1], -r[4], -r[7], kind.wide}, {r[2], r[5], r[8], kind.bend}, {}};
  const auto draw = [&](engine::Picture& picture, engine::Program program, float large, float least, float before) {
    picture.use(program);
    const std::array from{Read{cloud.texture(), Reads::Exact}};
    picture.cornerTextures(0, from);
    where.size[0] = large / kind.half; where.size[1] = least / static_cast<float>(h); where.size[2] = before;
    picture.forCorners(0, &where, sizeof where);
  };
  const std::uint32_t many = static_cast<std::uint32_t>(cloud.many()) * 6;
  frame.draw({.depth = depth, .clearDepth = true, .keepDepth = true, .area = area}, [&](engine::Picture& picture) { draw(picture, covers, cloud.covers, 3, 0); picture.draw(many); });
  frame.draw({.colour = whole, .depth = depth, .keepDepth = true, .area = area}, [&](engine::Picture& picture) {
    draw(picture, dotted, cloud.large, 3.2f * std::max(static_cast<float>(h) / 1080, 1.0f), 0.12f);
    const float bright[4]{1, 0, 0, 0};
    picture.forColours(0, bright, sizeof bright);
    picture.draw(many);
  });
}

}  // namespace drone
