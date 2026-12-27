#include "craft.h"

#include <algorithm>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>

namespace drone {

using engine::Movers, engine::StoredRoom, engine::Corner, engine::outOf;

namespace {

constexpr Vec3 BEAM_COLOUR{1.03f, 1, 0.92f};
constexpr float ARM_FROM = 0.0145f;               // m from the middle, along both sides: there the frame is an arm
constexpr float CELL = 0.0011f;                   // m: corners this close become one in the simple shape

/** Its two lights, ahead and down (drone_nn/hardware.py has the source of every figure): where, candela, how focused, its
 *  edge in degrees, how near it starts to shine, half its picture for shadows, and what of it glows: the
 *  chip itself ahead, the face of the lens below (blender/build_drone.py). Right on it, or one sees it float. size: half as wide. */
struct Light { Vec3 at; float candela, focus, edge, full, near, wide; Vec3 glows; float size; };
constexpr std::array<Light, 2> LIGHTS{{{{0.0224f, 0.0095f, 0}, 35.01f, 1, 70, 58, 0.06f, 70.5f, {0.02242f, 0.0095f, 0}, 0.00046f}, {{-0.0161f, 0, -0.0121f}, 186.6f, 11.613f, 50, 41, 0.02f, 50.5f, {-0.0161f, 0, -0.01207f}, 0.00465f}}};

int dyeOf(const std::string& name) {
  static const std::map<std::string, int> known{{"clear", HOLDERS}, {"nickel", MOTOR_CANS}, {"smoke", PROPELLERS}, {"foil", BATTERY}, {"housing", CAMERA}, {"sensor", SENSORS}, {"window", SENSORS}};
  const auto found = known.find(name);
  return found != known.end() ? found->second : name.starts_with("pcb_") ? BASE : -1;
}

/** The same with far fewer triangles: corners in one small cube that face the same way become one. */
StoredRoom::Chunk simpler(const StoredRoom::Chunk& from) {
  StoredRoom::Chunk made;
  made.corners = from.corners;
  for (const StoredRoom::Part& part : from.parts) {
    std::map<std::tuple<int, int, int, int>, std::uint32_t> first;
    std::set<std::array<std::uint32_t, 3>> told;
    const auto one = [&](std::uint32_t which) {
      const Corner& c = from.corners[which];
      const auto cell = [](float v) { return static_cast<int>(std::floor(v / CELL)); };
      return first.try_emplace({cell(c.x), cell(c.y), cell(c.z), c.wayX / 11000 * 8 + c.wayY / 11000}, which).first->second;
    };
    const std::uint32_t start = static_cast<std::uint32_t>(made.triangles.size());
    for (std::uint32_t t = part.from; t + 2 < part.from + part.corners; t += 3) {
      const std::array<std::uint32_t, 3> three{one(from.triangles[t]), one(from.triangles[t + 1]), one(from.triangles[t + 2])};
      if (three[0] == three[1] || three[1] == three[2] || three[0] == three[2]) continue;
      std::array<std::uint32_t, 3> sorted = three;
      std::sort(sorted.begin(), sorted.end());
      if (told.insert(sorted).second) made.triangles.insert(made.triangles.end(), three.begin(), three.end());
    }
    StoredRoom::Part now = part;
    now.from = start; now.corners = static_cast<std::uint32_t>(made.triangles.size()) - start;
    if (now.corners) made.parts.push_back(now);
    if (part.from < from.solid) made.solid = made.dark = static_cast<std::uint32_t>(made.triangles.size());
  }
  return made;
}

}  // namespace

Turn times(const Turn& a, const Turn& b) {
  Turn out{};
  for (std::size_t r = 0; r < 3; r++) for (std::size_t c = 0; c < 3; c++) for (std::size_t k = 0; k < 3; k++) out[r * 3 + c] += a[r * 3 + k] * b[k * 3 + c];
  return out;
}

Craft craftOf(engine::Window& window, const StoredRoom& room, Movers& movers, bool simple) {
  Craft craft;
  std::size_t from = room.materials.size();
  for (std::size_t k = 0; k < room.materials.size(); k++) if (room.materials[k].name == "pcb_frame") from = k;
  if (from == room.materials.size()) throw std::runtime_error("there is no drone in this room");
  StoredRoom::Chunk all = room.loadFrom(from);
  for (Corner& one : all.corners) { one.x -= room.left.x; one.y -= room.left.y; one.z -= room.left.z; }
  const auto name = [&](const StoredRoom::Part& part) { return room.materials[static_cast<std::size_t>(part.material)].name; };
  float x = 0, y = 0;                             // its camera is in front of its middle: that tells which way it faces
  for (const StoredRoom::Part& part : all.parts) if (name(part) == "housing") for (std::uint32_t k = part.from; k < part.from + part.corners; k++) { x += all.corners[all.triangles[k]].x; y += all.corners[all.triangles[k]].y; }
  craft.hung = std::atan2(y, x);
  const float c = std::cos(craft.hung), s = std::sin(craft.hung);
  for (int motor = -1; motor < 4; motor++) {
    StoredRoom::Chunk own;
    std::vector<std::uint32_t> number(all.corners.size(), ~0u);
    for (const StoredRoom::Part& part : all.parts) {
      const bool turns = name(part) == "smoke" || name(part) == "hub", board = name(part).starts_with("pcb_");
      if (turns != (motor >= 0)) continue;
      for (const bool arm : {false, true}) {      // the frame's arms reach out between the sides
        if (arm && !board) continue;
        const std::uint32_t start = static_cast<std::uint32_t>(own.triangles.size());
        for (std::uint32_t t = part.from; t + 2 < part.from + part.corners; t += 3) {
          float u = 0, v = 0;
          for (std::uint32_t k = t; k < t + 3; k++) { const Corner& one = all.corners[all.triangles[k]]; u += c * one.x + s * one.y; v += c * one.y - s * one.x; }
          if (motor >= 0) { const auto& [a, b] = MOTORS[static_cast<std::size_t>(motor)]; if (u * a < 0 || v * b < 0) continue; }
          if (board && (std::min(std::abs(u), std::abs(v)) / 3 > ARM_FROM) != arm) continue;
          for (std::uint32_t k = t; k < t + 3; k++) {
            std::uint32_t& to = number[all.triangles[k]];
            if (to == ~0u) { to = static_cast<std::uint32_t>(own.corners.size()); own.corners.push_back(all.corners[all.triangles[k]]); }
            own.triangles.push_back(to);
          }
        }
        const std::uint32_t many = static_cast<std::uint32_t>(own.triangles.size()) - start;
        if (!many) continue;
        own.parts.push_back({part.material, start, many, arm ? static_cast<int>(ARMS) : dyeOf(name(part)), board});
        if (room.materials[static_cast<std::size_t>(part.material)].surface != engine::Surface::Glass) own.solid = own.dark = start + many;
      }
    }
    craft.parts[static_cast<std::size_t>(motor + 1)] = movers.shape(window, room, own);
    if (motor < 0) {
      StoredRoom::Chunk lens; lens.corners = own.corners;
      for (const StoredRoom::Part& part : own.parts) if (name(part) == "optic") lens.triangles.insert(lens.triangles.end(), own.triangles.begin() + part.from, own.triangles.begin() + part.from + part.corners);
      Movers::Own look; look.paint.colour = {1, 0.97f, 0.89f};
      const engine::Texture white = window.texture({.dots = engine::Dots::Screen});
      const std::array<std::uint8_t, 4> dot{255, 255, 255, 255};
      window.fill(white, dot.data(), dot.size());
      look.pictures = {white, white, white};
      craft.glow = movers.look(look);
      lens.solid = lens.dark = static_cast<std::uint32_t>(lens.triangles.size());
      lens.parts.push_back({craft.glow, 0, lens.solid});
      craft.lens = movers.shape(window, room, lens);
    }
    if (simple && motor < 0) craft.simple = movers.shape(window, room, simpler(own));
  }
  return craft;
}

void shine(Movers& movers, Vec3 at, const Turn& r, const std::array<float, 2>& lit, float exposure, std::vector<Movers::Beam>* into, const engine::Solid* ends) {
  const Vec3 ahead{r[0], r[3], r[6]}, left{r[1], r[4], r[7]}, up{r[2], r[5], r[8]};
  for (std::size_t k = 0; k < 2; k++) {
    const Light& one = LIGHTS[k];
    if (into && lit[0] + lit[1] > 0.001f) into->push_back({at + outOf(r, one.at), k ? up * -1 : ahead, k ? ahead : up, BEAM_COLOUR * (lit[k] * one.candela / LUMENS), one.focus, std::cos(degrees(one.edge)), std::cos(degrees(one.full)), one.near, std::tan(degrees(one.wide))});
    if (into && ends && !into->empty()) {         // as far as its middle or its sides get
      Movers::Beam& made = into->back(); const Vec3 side = k ? left : up;
      made.reach = 0.1f;
      for (const float a : {-0.5f, 0.0f, 0.5f}) for (const Vec3& off : {side, k ? ahead : left}) { const Vec3 way = made.way + off * a; made.reach = std::max(made.reach, ends->free(made.at, way * (1 / engine::length(way)), 14)); }
      made.reach *= 1.1f;
    }
    if (lit[k] > 0.001f) movers.marks.push_back({at + outOf(r, one.glows), left * one.size, (k ? ahead : up) * one.size, BEAM_COLOUR * (40 * lit[k] / std::max(exposure, 1e-6f))});
  }
}

void fill(Movers& movers, int glow, float lit, float exposure) { movers.own[static_cast<std::size_t>(-1 - glow)].paint.glow = 0.22f * lit / std::max(exposure, 1e-6f); }

void darken(Movers& movers, Vec3 at, const Turn& r) {
  movers.dark.push_back({at, 0.026f});
  for (const auto& [a, b] : MOTORS) movers.dark.push_back({at + outOf(r, {a * ARM, b * ARM, 0.004f}), 0.015f});
}

}  // namespace drone
