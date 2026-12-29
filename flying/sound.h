// The drone's sounds, made on the spot: motors, air, bumps and scraping.
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <span>
#include <vector>

#include "engine/platform.h"
#include "kind.h"

namespace drone {

class Sound {
public:
  explicit Sound(const Kind& kind);
  /** One drone. near: how loud from here (1 = close by); sides: where each motor is, -1 left to 1 right; speed, slide: how fast it
   *  flies and scrapes, m/s; hard: how hard it hit something since the last time, m/s; blade: with a propeller. */
  struct Heard { int who; float near; std::array<float, 4> sides, rpm; float speed = 0, slide = 0, hard = 0; bool blade = false; };
  /** All that are to be heard now. hum: how much of the propellers to hear. */
  void frame(std::span<const Heard> drones, float hum);
  /** The click of the switch, then a soft chime going up, or falling. */
  void power(bool on);
  void quiet();

private:
  /** One that gets to a new value within some hundredths of a second, so nothing clicks. */
  struct Soft { float now = 0, goal = 0; float next() { return now += (goal - now) * 0.00139f; } };
  struct Filter {                                 // lets through what is around one pitch, or below it
    float a = 0, b1 = 0, b2 = 0, x1 = 0, x2 = 0, y1 = 0, y2 = 0, gain0 = 0, gain1 = 0;
    void band(float pitch, float q);
    void low(float pitch);
    float take(float x);
  };
  /** Something short: a tone or a puff that dies out. wait, attack, long: in samples. */
  struct Short { bool tone; float turn, step, size, fade; int wait, attack, left; float side; bool filtered; Filter filter; };
  /** What goes on as long as a drone is there. */
  struct Voice {
    int who = -1;
    Soft airSize, airPitch{2200, 2200}, scrapeSize, side;
    std::array<Soft, 4> pitch, size, sides;
    std::array<float, 4> turn{};
    Filter air, scrape;
    float since = 1;                              // s since its last knock
    bool silent() const { return airSize.goal <= 0 && airSize.now < 1e-5f && size[0].now + size[1].now + size[2].now + size[3].now + scrapeSize.now < 1e-5f; }
  };

  void make(float* pairs, int many);
  void knock(float hard, bool blade, float near, float side);
  void puff(float pitch, float q, float size, float seconds, float late, float side);
  void tone(float pitch, float size, float seconds, float late, float attack, float side, float soft);
  float hiss() { dice ^= dice << 13; dice ^= dice >> 17; dice ^= dice << 5; return static_cast<float>(dice) / 2147483648.0f - 1; }

  std::mutex lock;                                // for all of it
  float hover;                                    // rpm
  std::vector<float> wave;
  Soft all;
  std::vector<Voice> voices;
  std::vector<Short> shorts;
  std::array<std::vector<float>, 8> echoes;       // a small room with hard walls: four ways the sound goes round for each ear
  std::array<std::size_t, 8> at{};
  float loud = 0; std::uint32_t dice = 2463534242u;
  float unheard = 0;                              // s since the last picture
  std::unique_ptr<engine::Sounding> out;          // last: it uses all of the above
};

}  // namespace drone
