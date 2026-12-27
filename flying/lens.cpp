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
constexpr float FILL = 0.01830f, AMPLIFY = 24;    // how full a pixel gets per cd/m2, and how much it can amplify
constexpr int SEEN = 320;                         // what the camera makes of it
constexpr float HALF = 0.8727f, BEND = 0.0874f, REACHES = HALF * 1.24f;        // half of what it sees, radians, how its lens bends that, and half of what is drawn for it
}  // namespace

Lens::Lens(engine::Window& window_) : window(window_) {
  const auto pass = [&](std::span<const std::uint32_t> code, Dots dots, int textures) { return window.program(FULL, code, engine::Drawn{.dots = dots, .colourTextures = textures, .cornerValues = 0}); };
  meter = pass(METER, Dots::Number, 2); lens = pass(LENS, Dots::Plain, 2); show = pass(SHOW, Dots::Window, 1);
  for (Texture& one : meters) one = window.texture({.width = 1, .height = 1, .dots = Dots::Number, .drawn = true});
  grey = window.texture({.width = SEEN, .height = SEEN, .dots = Dots::Plain, .drawn = true});
}

engine::Eye Lens::eye(Vec3 at, const engine::Turn& r) {
  const float half = std::tan(REACHES);
  return {at + outOf(r, {0.0262f, 0, -0.004f}), {r[0], r[3], r[6]}, Vec3{r[1], r[4], r[7]} * -half, Vec3{r[2], r[5], r[8]} * half, 0.004f};
}

Texture Lens::develop(engine::Frame& frame, Texture light, int across, int down, const Now& now, Vec3 at, const engine::Turn& r) {
  if (wide != across || high != down) {
    if (wide) window.drop(whole);
    whole = window.texture({.width = wide = across, .height = high = down, .dots = Dots::Window, .drawn = true});
  }
  const auto run = [&](engine::Program program, Texture into, std::span<const Read> from, const void* told, std::size_t size) {
    frame.draw({.colour = into}, [&](engine::Picture& picture) { picture.use(program); picture.colourTextures(0, from); picture.forColours(0, told, size); picture.draw(4); });
  };
  const float most = AMPLIFY * FILL * LUMENS_;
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
  const struct { float spin[4], time, shake, most, spare; } told{{-now.w.y, now.w.z, -now.w.x, 0}, std::fmod(now.moment, 10.0f), 0.0007f * std::min(1.5f, now.rpm / hoverRpm()), most, 0};
  run(lens, grey, from, &told, sizeof told);

  struct { float shape, ring, x, y; } mark{static_cast<float>(across) / static_cast<float>(down), 0, 0, 0};
  if (now.ring) {
    const Vec3 to = *now.ring - eye(at, r).at, ahead{r[0], r[3], r[6]}, left{r[1], r[4], r[7]}, up{r[2], r[5], r[8]};
    if (const float far = engine::dot(to, ahead); far > 0.02f) {
      const float x = -engine::dot(to, left) / far / HALF, y = engine::dot(to, up) / far / HALF, off = std::hypot(x, y);
      float bent = off;                           // the lens bends it inwards, see lens.frag
      for (int n = 0; n < 12; n++) bent = off / (1 + BEND * bent * bent);
      const float part = off > 0 ? bent / off : 1;
      mark.ring = 1; mark.x = 0.5f + 0.5f * x * part; mark.y = 0.5f - 0.5f * y * part;
    }
  }
  const std::array small{Read{grey, Reads::Once}};
  run(show, whole, small, &mark, sizeof mark);
  return whole;
}

}  // namespace drone
