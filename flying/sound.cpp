#include "sound.h"

#include <algorithm>
#include <cmath>

namespace drone {

namespace {
constexpr float PI = 3.14159265f, RATE = engine::Sounding::RATE;
constexpr std::size_t WAVE = 4096;
// How strong each multiple of one turn is: two blades pass twice a turn, brushes spark six times.
constexpr std::array<float, 19> PARTS{0, 0.16f, 1, 0.1f, 0.5f, 0.07f, 0.42f, 0.05f, 0.22f, 0.04f, 0.12f, 0.03f, 0.2f, 0.02f, 0.07f, 0.02f, 0.06f, 0.01f, 0.08f};
constexpr std::array<float, 8> WAYS{0.0231f, 0.0293f, 0.0347f, 0.0419f, 0.0243f, 0.0281f, 0.0361f, 0.0407f};       // s
constexpr float DIES = 0.075f, ROOM = 0.016f;
}  // namespace

void Sound::Filter::band(float pitch, float q) {
  const float w = 2 * PI * std::min(pitch, 0.45f * RATE) / RATE, k = std::sin(w) / (2 * q);
  a = k / (1 + k); gain0 = 1; gain1 = 0; b1 = -2 * std::cos(w) / (1 + k); b2 = (1 - k) / (1 + k);
}
void Sound::Filter::low(float pitch) {
  const float w = 2 * PI * pitch / RATE, k = std::sin(w) / (2 * 1.122f), c = std::cos(w);
  a = (1 - c) / 2 / (1 + k); gain0 = 0; gain1 = 1; b1 = -2 * c / (1 + k); b2 = (1 - k) / (1 + k);
}
float Sound::Filter::take(float x) {
  const float y = a * (gain0 * (x - x2) + gain1 * (x + 2 * x1 + x2)) - b1 * y1 - b2 * y2;
  x2 = x1; x1 = x; y2 = y1; y1 = y;
  return y;
}

Sound::Sound() : wave(WAVE + 1) {
  float most = 0;
  for (std::size_t k = 0; k <= WAVE; k++) {
    for (std::size_t n = 1; n < PARTS.size(); n++) wave[k] += PARTS[n] * std::sin(2 * PI * static_cast<float>(n * (k % WAVE)) / WAVE);
    most = std::max(most, std::abs(wave[k]));
  }
  for (float& one : wave) one /= most;
  for (std::size_t k = 0; k < echoes.size(); k++) echoes[k].resize(static_cast<std::size_t>(WAYS[k] * RATE));
  out = std::make_unique<engine::Sounding>([this](float* pairs, int many) { make(pairs, many); });
}

void Sound::frame(std::span<const Heard> drones, float hum) {
  {
    const std::lock_guard held(lock);
    all.goal = 0.5f; unheard = 0;
    const auto heard = [&](int who) { return std::any_of(drones.begin(), drones.end(), [&](const Heard& one) { return one.who == who; }); };
    for (Voice& one : voices) if (one.who >= 0 && !heard(one.who)) {               // too far away now
      one.who = -1; one.airSize.goal = one.scrapeSize.goal = 0;
      for (Soft& each : one.size) each.goal = 0;
    }
    for (const Heard& one : drones) {
      auto found = std::find_if(voices.begin(), voices.end(), [&](const Voice& each) { return each.who == one.who; });
      if (found == voices.end()) found = std::find_if(voices.begin(), voices.end(), [](const Voice& each) { return each.who < 0 && each.silent(); });
      if (found == voices.end()) { voices.emplace_back(); found = voices.end() - 1; found->scrape.band(3800, 1.2f); }
      Voice& its = *found;
      its.who = one.who;
      float strong = 0;
      for (std::size_t k = 0; k < 4; k++) {
        const float part = one.rpm[k] / hoverRpm();
        its.pitch[k].goal = one.rpm[k] / 60; its.size[k].goal = 0.1f * hum * one.near * std::min(std::pow(part, 1.8f), 2.0f); its.sides[k].goal = one.sides[k];
        strong += part * part * part / 4;
      }
      strong = std::min(strong, 2.5f);
      its.airSize.goal = hum * one.near * (0.05f * strong + 0.008f * one.speed); its.airPitch.goal = 2200 + 500 * strong + 150 * one.speed;
      its.scrapeSize.goal = one.near * 0.12f * std::min(one.slide, 1.5f); its.side.goal = (one.sides[0] + one.sides[2]) / 2;
      if ((one.hard >= 0.12f || one.blade) && its.since > 0.035f) { its.since = 0; knock(std::min(one.hard, 5.0f), one.blade, one.near, its.side.goal); }
    }
  }
  out->on(true);
}

/** Something light and hard hitting something: a click and a few short plastic tones. */
void Sound::knock(float hard, bool blade, float near, float side) {
  const float much = near * std::min(0.9f, 0.12f + 0.22f * hard);
  if (blade) puff(4800, 2, 0.5f * near * std::min(1.0f, 0.3f + hard), 0.05f, 0, side);         // the propeller ticking against it
  if (hard < 0.12f) return;
  puff(1800, 0.7f, much, 0.03f, 0, side);
  constexpr float TONES[4][3] = {{420, 0.5f, 0.09f}, {980, 0.4f, 0.06f}, {2350, 0.25f, 0.04f}, {3900, 0.15f, 0.025f}};
  for (const auto& [high, part, seconds] : TONES) tone(high * (1 + 0.08f * hiss()), much * part, seconds * (0.7f + 0.3f * hard), 0, 0, side, 0);
}

void Sound::power(bool on) {
  {
    const std::lock_guard held(lock);
    all.goal = 0.5f;
    const float soft = on ? 5200 : 3200;
    puff(3100, 3, 0.3f, 0.018f, 0.02f, 0); puff(1700, 3, 0.2f, 0.018f, 0.032f, 0);       // a switch clicks twice: down and home
    // Each note rings on into the next, with a little of the higher tones of a struck bar.
    constexpr float UP[3][3] = {{0.05f, 587.33f, 0.5f}, {0.15f, 880, 0.55f}, {0.25f, 1174.66f, 0.9f}}, DOWN[2][3] = {{0.05f, 880, 0.45f}, {0.17f, 587.33f, 0.8f}};
    constexpr float BAR[3][3] = {{1, 0.2f, 1}, {2, 0.05f, 0.6f}, {3.93f, 0.025f, 0.25f}};
    const auto note = [&](const float (&one)[3]) { for (const auto& [times, part, share] : BAR) tone(one[1] * times, part, one[2] * share, one[0] + 0.02f, 0.006f, 0, soft); };
    if (on) for (const auto& one : UP) note(one); else for (const auto& one : DOWN) note(one);
  }
  out->on(true);
}

void Sound::quiet() {
  const std::lock_guard held(lock);
  all.goal = 0;
}

void Sound::puff(float high, float q, float much, float seconds, float late, float side) {
  Short one{false, 0, 0, much, std::pow(1e-4f / much, 1 / (seconds * RATE)), static_cast<int>(late * RATE), 0, static_cast<int>(seconds * RATE), side, true, {}};
  one.filter.band(high, q);
  shorts.push_back(one);
}
void Sound::tone(float high, float much, float seconds, float late, float attack, float side, float soft) {
  Short one{true, 0, high / RATE, much, std::pow(1e-4f / much, 1 / (seconds * RATE)), static_cast<int>(late * RATE), static_cast<int>(attack * RATE), static_cast<int>((seconds + attack) * RATE), side, soft > 0, {}};
  if (soft > 0) one.filter.low(soft);
  shorts.push_back(one);
}

void Sound::make(float* pairs, int many) {
  const std::lock_guard held(lock);
  for (Voice& one : voices) { one.since += static_cast<float>(many) / RATE; one.air.band(one.airPitch.now, 0.6f); }
  unheard += static_cast<float>(many) / RATE;
  if (unheard > 0.3f && shorts.empty()) all.goal = 0;       // nothing is drawn while the view is hidden, so nothing should be heard either
  if (all.goal <= 0 && all.now < 1e-5f) { std::fill(pairs, pairs + 2 * many, 0.0f); return; }
  static const std::array<float, 8> stays = [] { std::array<float, 8> made{}; for (std::size_t k = 0; k < 8; k++) made[k] = std::exp(-WAYS[k] / DIES); return made; }();
  const auto add = [](float& left, float& right, float v, float pan) { const float x = (std::clamp(pan, -1.0f, 1.0f) + 1) * PI / 4; left += v * std::cos(x); right += v * std::sin(x); };
  for (int n = 0; n < many; n++) {
    float left = 0, right = 0;
    for (Voice& one : voices) {
      if (one.who < 0 && one.silent()) continue;
      for (std::size_t k = 0; k < 4; k++) {
        one.turn[k] += one.pitch[k].next() / RATE; one.turn[k] -= std::floor(one.turn[k]);
        const float x = one.turn[k] * WAVE; const std::size_t low = static_cast<std::size_t>(x);
        add(left, right, one.size[k].next() * (wave[low] + (wave[low + 1] - wave[low]) * (x - static_cast<float>(low))), one.sides[k].next());
      }
      one.airPitch.next();
      add(left, right, one.air.take(hiss()) * one.airSize.next() + one.scrape.take(hiss()) * one.scrapeSize.next(), one.side.next());
    }
    for (Short& one : shorts) {
      if (one.wait > 0) { one.wait--; continue; }
      if (one.left <= 0) continue;
      one.left--;
      float v = one.tone ? std::sin(2 * PI * one.turn) : hiss();
      one.turn += one.step; one.turn -= std::floor(one.turn);
      if (one.filtered) v = one.filter.take(v);
      if (one.attack > 0) { v *= 0.5f; one.attack--; } else one.size *= one.fade;
      add(left, right, v * one.size, one.side);
    }
    const float in = (left + right) * 0.5f; float back[2] = {0, 0};
    for (std::size_t k = 0; k < echoes.size(); k++) {
      float& there = echoes[k][at[k]];
      back[k / 4] += there;
      there = in + there * stays[k];
      at[k] = (at[k] + 1) % echoes[k].size();
    }
    const float whole = all.next();
    left = (left + ROOM * back[0]) * whole; right = (right + ROOM * back[1]) * whole;
    // What is loud gets a little less loud.
    const float now = std::max(std::abs(left), std::abs(right));
    loud += (now - loud) * (now > loud ? 0.0069f : 0.000083f);
    const float over = std::max(20 * std::log10(std::max(loud, 1e-5f)) + 24, 0.0f), less = over < 30 ? 0.9167f * over * over / 60 : 13.75f + 0.9167f * (over - 30);
    const float gain = 1.84f * std::pow(10.0f, -less / 20);
    pairs[2 * n] = std::clamp(left * gain, -1.0f, 1.0f); pairs[2 * n + 1] = std::clamp(right * gain, -1.0f, 1.0f);
  }
  std::erase_if(shorts, [](const Short& one) { return one.wait <= 0 && one.left <= 0; });
}

}  // namespace drone
