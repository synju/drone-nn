#include "kind.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <stdexcept>

namespace drone {

Kind::Kind(const char* told) {
  std::map<std::string, std::vector<float>> all;
  std::istringstream lines(told ? told : "");
  for (std::string line; std::getline(lines, line);) {
    std::istringstream words(line); std::string name;
    words >> name;
    if (name == "look") { std::getline(words >> std::ws, look); continue; }
    for (float one; words >> one;) all[name].push_back(one);
  }
  const auto list = [&](const char* name, std::size_t many = 0) -> const std::vector<float>& {
    const auto found = all.find(name);
    if (found == all.end() || found->second.empty() || (many && found->second.size() != many)) throw std::runtime_error(std::string("this drone's file does not say its ") + name);
    return found->second;
  };
  const auto one = [&](const char* name) { return list(name, 1)[0]; };
  const auto three = [&](const char* name) { const auto& v = list(name, 3); return Vec3{v[0], v[1], v[2]}; };
  const auto some = [&]<std::size_t N>(const char* name, std::array<float, N>& into) { std::ranges::copy(list(name, N), into.begin()); };

  propellers = static_cast<std::size_t>(one("propellers"));
  mass = one("mass"); arm = one("arm"); blade = one("blade"); bladesAt = one("blades_at"); twist = one("twist"); inertia = three("inertia");
  linear = one("linear"); square = one("square"); most = one("thrust_most"); idle = one("thrust_idle"); wheel = one("prop_inertia") * 2 * PI / 60;
  speedUp = one("speed_up"); slowDown = one("slow_down"); slowsBySquare = one("slows_by_square") > 0; coasts = one("coasts"); eager = one("eager"); fullVolts = one("full_volts"); air = three("air");
  grams = list("grams"); amps = list("amps", grams.size()); together = one("together") > 0; moreAmps = one("more_amps"); boardWatts = one("board_watts"); boardAmps = one("board_amps");
  restVolts = list("rest_volts"); sagOhms = one("sag_ohms"); batteryAh = one("battery_ah"); lampAmps = one("lamp_amps"); some("lamp_volts", lampVolts);
  groundNearest = one("ground_nearest"); groundReach = one("ground_reach");
  const auto& ring = list("round", 3); round = static_cast<int>(ring[0]); roundAt = ring[1]; roundSize = ring[2];
  const auto& outside = list("balls");
  for (std::size_t k = 0; k + 3 < outside.size(); k += 4) balls.push_back({outside[k], outside[k + 1], outside[k + 2], outside[k + 3]});
  knocks = one("knocks");
  standsAt = one("stands_at"); some("feet", feet); tall = one("tall"); some("needs", needs); some("edge", edge);
  zoom = one("zoom"); some("zooms", zooms); some("beside", beside); nearest = one("nearest"); tight = one("tight"); loud = one("loud");
  some("stream", stream); tones = list("tones");
  far = one("far"); cell = one("cell"); some("dark", dark); seat = one("seat"); larger = one("larger");
  for (std::size_t k = 0; k < 2; k++) { const auto& v = list(k ? "down_lamp" : "front_lamp", 7); lights[k] = {{v[0], v[1], v[2]}, {v[3], v[4], v[5]}, v[6]}; }
  eyeAt = three("eye_at"); half = one("eye_half"); bend = one("eye_bend"); read = one("eye_read"); light = one("eye_light"); fill = one("eye_fill"); amplify = one("eye_amplify");
  pixels = one("eye_pixels"); full = one("eye_full"); before = one("eye_before"); after = one("eye_after"); some("soft", soft); stripes = one("stripes"); wide = one("eye_shape"); colour = one("eye_colour") > 0;
  const auto& s = list("scanner", 14); scanner = {{s[0], s[1], s[2]}, s[3], s[4], s[5], s[6], s[7], s[8], s[9], s[10], s[11], s[12], s[13]};
  hover = rpmFor(mass * GRAVITY / 4);
}

float Kind::rpmFor(float n) const { return n > 0 ? (-linear + std::sqrt(linear * linear + 4 * square * n)) / (2 * square) : 0; }
float Kind::thrustAt(float rpm) const { return std::max(linear * rpm + square * rpm * rpm, 0.0f); }

}  // namespace drone
