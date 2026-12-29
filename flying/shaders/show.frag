#version 450
// That picture as large as fits, in the middle, smoothly enlarged. What is marked is measured as if it were 320 high.
layout(set = 2, binding = 0) uniform sampler2D from;
layout(set = 3, binding = 0) uniform Here { float shape, ring; vec2 spot, dotSpot; float dot_, lines, wide; };     // shape: of the screen; wide: of the picture; ring, dot_: there is one, at that spot; lines: see lens.h
layout(location = 0) in vec2 at;
layout(location = 0) out vec4 result;
void main() {
  vec2 p = (at - 0.5) * vec2(max(shape / wide, 1.0), max(wide / shape, 1.0)) + 0.5, size = vec2(textureSize(from, 0));
  if (p.x < 0.0 || p.y < 0.0 || p.x > 1.0 || p.y > 1.0) { result = vec4(0.0, 0.0, 0.0, 1.0); return; }
  float step_ = fwidth(p.y) * size.y;               // pixels of it in one of the screen
  if (step_ > 1.0) {                              // smaller: the mean of them
    int n = int(min(ceil(step_), 4.0)); vec3 sum = vec3(0.0);
    for (int x = 0; x < n; x++) for (int y = 0; y < n; y++) sum += textureLod(from, p + ((vec2(x, y) + 0.5) / float(n) - 0.5) * step_ / size, 0.0).rgb;
    result = vec4(sum / float(n * n), 1.0);
  } else {
    vec2 q = p * size - 0.5, f = fract(q); q = floor(q);
    vec2 a = (1.0 - f) * (1.0 - f) * (1.0 - f) / 6.0, b = (4.0 - 6.0 * f * f + 3.0 * f * f * f) / 6.0, d = f * f * f / 6.0, c = 1.0 - a - b - d;
    vec2 g0 = a + b, g1 = c + d, h0 = (q - 0.5 + b / g0) / size, h1 = (q + 1.5 + d / g1) / size;
    vec3 soft = g0.y * (g0.x * textureLod(from, vec2(h0.x, h0.y), 0.0).rgb + g1.x * textureLod(from, vec2(h1.x, h0.y), 0.0).rgb)
              + g1.y * (g0.x * textureLod(from, vec2(h0.x, h1.y), 0.0).rgb + g1.x * textureLod(from, vec2(h1.x, h1.y), 0.0).rgb);
    result = vec4(mix(soft, textureLod(from, p, 0.0).rgb, 0.4), 1.0);            // the smooth way alone would blur it
  }
  vec2 u = (p - 0.5) * vec2(wide, 1.0);             // from the middle, 1 = its height
  if (lines > 0.0) {
    float off = abs(abs(u.x * 2.0) - lines) * 160.0, soft_ = fwidth(u.x) * 320.0;
    result.rgb = mix(result.rgb, vec3(0.92, 0.125, 0.125), 1.0 - smoothstep(0.75 - soft_ * 0.5, 0.75 + soft_ * 0.5, off));
  }
  if (ring > 0.5) {
    float off = length(u - spot) * 320.0, soft_ = fwidth(off);
    float in_ = max(1.0 - smoothstep(1.2 - soft_, 1.2, abs(off - 9.0)), 1.0 - smoothstep(2.0 - soft_, 2.0, off));
    result.rgb = mix(result.rgb, vec3(1.0, 0.54, 0.165), in_);
  }
  if (dot_ > 0.5) {                              // as wide as in the network's picture, see EYE_DOT in hardware.py
    float off = length(u - dotSpot) * 320.0, soft_ = fwidth(off);
    result.rgb = mix(result.rgb, vec3(0.92, 0.125, 0.125), 1.0 - smoothstep(4.25 - soft_, 4.25, off));
  }
}
