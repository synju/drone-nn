#include "craft.h"

#include <algorithm>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>

#include "engine/image.h"

namespace drone {

using engine::Movers, engine::StoredRoom, engine::Corner, engine::outOf;

namespace {

constexpr Vec3 BEAM_COLOUR{1.03f, 1, 0.92f};

/** Its two lights, ahead and down (drone_nn/hardware.py has the source of every figure): candela, how focused, its edge in degrees,
 *  how near it starts to shine, half its picture for shadows. Where they are and what of them glows is the drone's own: the chip itself
 *  ahead, the face of the lens below. Right on it, or one sees it float. */
struct Light { float candela, focus, edge, full, near, wide; };
constexpr std::array<Light, 2> LIGHTS{{{35.01f, 1, 70, 58, 0.06f, 70.5f}, {186.6f, 11.613f, 50, 41, 0.02f, 50.5f}}};

/** look.txt: what blender/look_of.py says about a drone, a line for each thing. */
struct Told {
  struct Material { std::string kind, picture; engine::Paint paint; };
  struct Part { int material, dye; std::uint32_t from, corners; bool printed, lens; };
  struct Shape { std::uint32_t points = 0, corners = 0; std::vector<Part> parts; };
  std::vector<Material> materials; std::vector<Shape> shapes;
  explicit Told(const std::string& folder) {
    std::ifstream file(folder + "/look.txt");
    for (std::string line, what; std::getline(file, line);) {
      std::istringstream words(line);
      words >> what;
      if (what == "material") {
        Material one; engine::Paint& p = one.paint;
        words >> one.kind >> p.colour.x >> p.colour.y >> p.colour.z >> p.rough >> p.metal >> p.tint.x >> p.tint.y >> p.tint.z >> p.glow >> one.picture;
        materials.push_back(one);
      } else if (what == "shape") { Shape one; words >> one.points >> one.corners; shapes.push_back(one); }
      else if (what == "part" && !shapes.empty()) { Part one{}; words >> one.material >> one.from >> one.corners >> one.dye >> one.printed >> one.lens; shapes.back().parts.push_back(one); }
      if (!words) throw std::runtime_error(folder + "/look.txt can't be read: " + line);
    }
    if (shapes.size() != 9) throw std::runtime_error("there is no look for this drone in " + folder + ": see blender/look_of.py");
  }
};

/** The same with far fewer triangles: corners in one small cube that face the same way become one. */
StoredRoom::Chunk simpler(const StoredRoom::Chunk& from, float cell_) {
  StoredRoom::Chunk made;
  made.corners = from.corners;
  for (const StoredRoom::Part& part : from.parts) {
    std::map<std::tuple<int, int, int, int>, std::uint32_t> first;
    std::set<std::array<std::uint32_t, 3>> told;
    const auto one = [&](std::uint32_t which) {
      const Corner& c = from.corners[which];
      const auto cell = [cell_](float v) { return static_cast<int>(std::floor(v / cell_)); };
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

Paints paintsOf(engine::Window& window, const Kind& kind) {
  Paints made;
  made.white = window.texture({.dots = engine::Dots::Screen});
  const std::array<std::uint8_t, 4> dot{255, 255, 255, 255};
  window.fill(made.white, dot.data(), dot.size());
  for (const Told::Material& one : Told(kind.look).materials) {
    Movers::Own own; own.paint = one.paint; own.pictures = {made.white, made.white, made.white};
    if (one.kind == "glass") own.surface = engine::Surface::Glass;
    if (one.kind == "art") {
      own.surface = engine::Surface::Art;
      const engine::Image image = engine::readImage(kind.look + "/" + one.picture);
      own.pictures[0] = window.texture({.width = image.width, .height = image.height, .dots = engine::Dots::Screen, .levels = 0});
      window.fill(own.pictures[0], image.dots.data(), image.dots.size(), 0, 0, true);
    }
    made.all.push_back(own);
  }
  return made;
}

Craft craftOf(engine::Window& window, const Kind& kind, const Paints& paints, const StoredRoom& room, Movers& movers, bool simple) {
  Craft craft;
  const Told told(kind.look);
  std::vector<int> looks;
  for (const Movers::Own& one : paints.all) looks.push_back(movers.look(one));
  std::ifstream file(kind.look + "/look.bin", std::ios::binary);
  for (std::size_t k = 0; k < told.shapes.size(); k++) {
    const Told::Shape& from = told.shapes[k];
    StoredRoom::Chunk own, lens;
    std::vector<float> all(std::size_t{from.points} * 9);          // place, which way it faces, place in its picture, whether at an edge
    own.triangles.resize(from.corners);
    file.read(reinterpret_cast<char*>(all.data()), static_cast<std::streamsize>(all.size() * 4)); file.read(reinterpret_cast<char*>(own.triangles.data()), static_cast<std::streamsize>(own.triangles.size() * 4));
    if (!file || std::ranges::any_of(own.triangles, [&](std::uint32_t one) { return one >= from.points; })) throw std::runtime_error(kind.look + "/look.bin does not belong to its look.txt");
    own.corners.resize(from.points);
    for (std::size_t n = 0; n < from.points; n++) {
      const float* one = &all[n * 9]; Corner& corner = own.corners[n];
      corner.x = one[0]; corner.y = one[1]; corner.z = one[2]; engine::packedWay(one + 3, corner); corner.u = one[6]; corner.v = one[7];
      corner.more = static_cast<std::uint32_t>(std::lround(std::clamp(one[8], 0.0f, 1.0f) * 63)) << 26;
    }
    for (const Told::Part& part : from.parts) {
      const std::size_t material = static_cast<std::size_t>(part.material);
      own.parts.push_back({looks.at(material), part.from, part.corners, part.dye, part.printed});
      if (paints.all[material].surface != engine::Surface::Glass) own.solid = own.dark = part.from + part.corners;
      if (part.lens) lens.triangles.insert(lens.triangles.end(), own.triangles.begin() + part.from, own.triangles.begin() + part.from + part.corners);
    }
    craft.parts[k] = movers.shape(window, room, own);
    if (k) continue;
    lens.corners = own.corners;
    Movers::Own look; look.paint.colour = {1, 0.97f, 0.89f}; look.pictures = {paints.white, paints.white, paints.white};
    craft.glow = movers.look(look);
    lens.solid = lens.dark = static_cast<std::uint32_t>(lens.triangles.size());
    lens.parts.push_back({craft.glow, 0, lens.solid});
    craft.lens = movers.shape(window, room, lens);
    if (simple) craft.simple = movers.shape(window, room, simpler(own, kind.cell));
  }
  return craft;
}

void shine(Movers& movers, const Kind& kind, Vec3 at, const Turn& r, const std::array<float, 2>& lit, float exposure, std::vector<Movers::Beam>* into, const engine::Solid* ends) {
  const Vec3 ahead{r[0], r[3], r[6]}, left{r[1], r[4], r[7]}, up{r[2], r[5], r[8]};
  for (std::size_t k = 0; k < 2; k++) {
    const Light& one = LIGHTS[k]; const Kind::Light& its = kind.lights[k];
    if (into && lit[0] + lit[1] > 0.001f) into->push_back({at + outOf(r, its.at), k ? up * -1 : ahead, k ? ahead : up, BEAM_COLOUR * (lit[k] * one.candela / LUMENS), one.focus, std::cos(degrees(one.edge)), std::cos(degrees(one.full)), one.near, std::tan(degrees(one.wide))});
    if (into && ends && !into->empty()) {         // as far as its middle or its sides get
      Movers::Beam& made = into->back(); const Vec3 side = k ? left : up;
      made.reach = 0.1f;
      for (const float a : {-0.5f, 0.0f, 0.5f}) for (const Vec3& off : {side, k ? ahead : left}) { const Vec3 way = made.way + off * a; made.reach = std::max(made.reach, ends->free(made.at, way * (1 / engine::length(way)), 14)); }
      made.reach *= 1.1f;
    }
    if (lit[k] > 0.001f) movers.marks.push_back({at + outOf(r, its.glows), left * its.size, (k ? ahead : up) * its.size, BEAM_COLOUR * (40 * lit[k] / std::max(exposure, 1e-6f))});
  }
}

void fill(Movers& movers, int glow, float lit, float exposure) { movers.own[static_cast<std::size_t>(-1 - glow)].paint.glow = 0.22f * lit / std::max(exposure, 1e-6f); }

void darken(Movers& movers, const Kind& kind, Vec3 at, const Turn& r) {
  const auto& d = kind.dark;
  movers.dark.push_back({at + outOf(r, {d[0], d[1], d[2]}), d[3]});
  for (std::size_t k = 0; k < 4; k++) movers.dark.push_back({at + outOf(r, kind.motor(k) + Vec3{d[4], d[5], d[6]}), d[7]});
}

}  // namespace drone
