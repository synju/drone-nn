#version 450
// The drone's camera, a Himax HM01B0: 320 x 320 grey pixels behind a tiny wide lens. It sets its own exposure, reads its rows
// one after another and is noisy in the dark.
layout(set = 2, binding = 0) uniform sampler2D picture;
layout(set = 2, binding = 1) uniform sampler2D meter;
layout(set = 3, binding = 0) uniform Here { vec4 spin; float time, shake, most; };
layout(location = 0) in vec2 at;                  // from its top left
layout(location = 0) out vec4 result;
const float HALF = 0.8727, BEND = 0.0874, WIDE = 1.24;       // 87 degrees across; the picture drawn reaches further, for the bent corners
float dice(vec2 p, float n) {                     // no pattern, however long you look
  uvec3 q = uvec3(uint(p.x), uint(p.y), uint(n)) * 1664525u + 1013904223u;
  q.x += q.y * q.z; q.y += q.z * q.x; q.z += q.x * q.y; q ^= q >> 16u; q.x += q.y * q.z; q.y += q.z * q.x;
  return float(q.y >> 8u) / 16777216.0;
}
void main() {
  float gain = texelFetch(meter, ivec2(0), 0).r, sum = 0.0, much = gain * 24.0 / most, seconds = 0.0213 * min(much, 1.0), up = 1.0 - at.y; vec2 pixel = floor(vec2(at.x, up) * 320.0);
  for (int k = 0; k < 9; k++) {
    vec2 in_ = vec2(mod(float(k) * 4.0 + 0.5, 9.0) / 9.0, (float(k) + 0.5) / 9.0);
    vec2 p = (pixel - 0.35 + in_ * 1.7) / 160.0 - 1.0;       // a cheap lens is a little soft
    p *= 1.0 + BEND * dot(p, p);
    vec2 d = p * HALF;
    // Top rows are read first, bottom rows 20 ms later, and each collects light before that, up to 21 ms.
    float late = -up * 0.02005 + (float(k) / 8.0 - 1.0) * seconds;
    d += late * vec2(-spin.y - spin.z * d.y, spin.x + spin.z * d.x);
    d += shake * vec2(sin(up * 47.0 + time * 311.0), cos(up * 39.0 + time * 273.0));       // the motors shake it
    vec2 there = d / (HALF * WIDE) * 0.5 + 0.5;
    sum += min(dot(textureLod(picture, vec2(there.x, 1.0 - there.y), 0.0).rgb, vec3(0.299, 0.587, 0.114)) * gain, 4.0);
  }
  vec2 o = (at * 2.0 - 1.0) * HALF;
  float v = min(sum / 9.0 * pow(1.0 + dot(o, o), -0.9), 1.0);
  float grain = dice(pixel, time * 1000.0) + dice(pixel + 400.0, time * 1000.0) - 1.0, line = dice(vec2(pixel.x, 900.0), 1.0) - 0.5;
  float more = max(much, 1.0), before = min(exp2(floor(log2(more))), 8.0);       // in little light it amplifies, noise and all: some of it before it is numbers
  float share = more / 7413.1, dark = 5.24 + 16.64 / (before * before);          // of a full pixel's electrons (hardware.py)
  v += grain * 2.449 * sqrt(v * share + dark * share * share + 0.00000128) + line * 0.0016 * more;
  result = vec4(vec3(pow(clamp(v, 0.0, 1.0), 1.0 / 2.2)), 1.0);
}
