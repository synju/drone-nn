#version 450
// The drone's camera, in colour or in grey, as many pixels high as `high`. It sets its own exposure and is noisy in the dark. Its
// figures are in the drone's file in drone_nn/drones/. lens: half of what it sees up and down, a metre away; how it bends that; seconds
// from reading the top row to the bottom one, 0 if all at once; and that it collects light at most. noise: electrons in a full pixel, those
// of its noise before and after it amplifies, squared, and what rounding adds. soft: how soft its lens is, in pixels: from, over;
// stripes: how much its columns differ; wide: how much wider it is than high; colour: 1 if behind every four pixels one sees red, two green and one blue.
layout(set = 2, binding = 0) uniform sampler2D picture;
layout(set = 2, binding = 1) uniform sampler2D meter;
layout(set = 3, binding = 0) uniform Here { vec4 spin; float time, shake, most, amplify; vec4 lens, noise; vec2 soft; float stripes, wide, high, colour; };
layout(location = 0) in vec2 at;                  // from its top left
layout(location = 0) out vec4 result;
const float WIDE = 1.24;                          // the picture drawn reaches further, for the bent corners and when it turns
float dice(vec2 p, float n) {                     // no pattern, however long you look
  uvec3 q = uvec3(uint(p.x), uint(p.y), uint(n)) * 1664525u + 1013904223u;
  q.x += q.y * q.z; q.y += q.z * q.x; q.z += q.x * q.y; q ^= q >> 16u; q.x += q.y * q.z; q.y += q.z * q.x;
  return float(q.y >> 8u) / 16777216.0;
}
float grain(vec2 p) { return dice(p, time * 1000.0) + dice(p + 4000.0, time * 1000.0) - 1.0; }
void main() {
  float gain = texelFetch(meter, ivec2(0), 0).r, much = gain * amplify / most, seconds = lens.w * min(much, 1.0), up = 1.0 - at.y;
  vec2 shape = vec2(wide, 1.0), pixel = floor(vec2(at.x * wide, up) * high); vec3 sum = vec3(0.0);
  for (int k = 0; k < 9; k++) {
    vec2 in_ = vec2(mod(float(k) * 4.0 + 0.5, 9.0) / 9.0, (float(k) + 0.5) / 9.0);
    vec2 p = (pixel - soft.x + in_ * soft.y) / (high * 0.5) - shape;
    p *= 1.0 + lens.y * dot(p, p);
    vec2 d = p * lens.x;
    float late = -up * lens.z + (float(k) / 8.0 - 1.0) * seconds;       // it collects light for a while before
    d += late * vec2(-spin.y - spin.z * d.y, spin.x + spin.z * d.x);
    float row = lens.z > 0.0 ? up : 0.0;
    d += shake * vec2(sin(row * 47.0 + time * 311.0), cos(row * 39.0 + time * 273.0));       // the motors shake it
    vec2 there = d / (lens.x * WIDE * shape) * 0.5 + 0.5;
    vec3 light = textureLod(picture, vec2(there.x, 1.0 - there.y), 0.0).rgb;
    sum += min((colour > 0.5 ? light : vec3(dot(light, vec3(0.299, 0.587, 0.114)))) * gain, 4.0);
  }
  vec2 o = (at * 2.0 - 1.0) * shape * lens.x;
  vec3 v = min(sum / 9.0 * pow(1.0 + dot(o, o), -0.9), 1.0), grains = vec3(grain(pixel)), share_ = vec3(1.0);
  if (colour > 0.5) { grains.y = grain(pixel + vec2(8000.0, 0.0)); grains.z = grain(pixel + vec2(0.0, 8000.0)); share_ = vec3(0.25, 0.5, 0.25); }
  float line = dice(vec2(pixel.x, 9000.0), 1.0) - 0.5;
  float more = max(much, 1.0), before = min(exp2(floor(log2(more))), 8.0);       // in little light it amplifies, noise and all: some of it before it is numbers
  float share = more / noise.x, dark = noise.y + noise.z / (before * before);    // of a full pixel's electrons
  v += grains * 2.449 * sqrt((v * share + dark * share * share + noise.w) / share_) + line * stripes * more;
  result = vec4(pow(clamp(v, 0.0, 1.0), vec3(1.0 / 2.2)), 1.0);
}
