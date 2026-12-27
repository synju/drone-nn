#version 450
// That small picture, large: smoothly enlarged and square, in the middle.
layout(set = 2, binding = 0) uniform sampler2D from;
layout(set = 3, binding = 0) uniform Here { float shape, ring; vec2 spot; };          // ring: there is one, round that spot
layout(location = 0) in vec2 at;
layout(location = 0) out vec4 result;
void main() {
  vec2 p = (at - 0.5) * vec2(max(shape, 1.0), max(1.0 / shape, 1.0)) + 0.5;
  if (p.x < 0.0 || p.y < 0.0 || p.x > 1.0 || p.y > 1.0) { result = vec4(0.0, 0.0, 0.0, 1.0); return; }
  vec2 q = p * 320.0 - 0.5, f = fract(q); q = floor(q);
  vec2 a = (1.0 - f) * (1.0 - f) * (1.0 - f) / 6.0, b = (4.0 - 6.0 * f * f + 3.0 * f * f * f) / 6.0, d = f * f * f / 6.0, c = 1.0 - a - b - d;
  vec2 g0 = a + b, g1 = c + d, h0 = (q - 0.5 + b / g0) / 320.0, h1 = (q + 1.5 + d / g1) / 320.0;
  vec3 soft = g0.y * (g0.x * textureLod(from, vec2(h0.x, h0.y), 0.0).rgb + g1.x * textureLod(from, vec2(h1.x, h0.y), 0.0).rgb)
            + g1.y * (g0.x * textureLod(from, vec2(h0.x, h1.y), 0.0).rgb + g1.x * textureLod(from, vec2(h1.x, h1.y), 0.0).rgb);
  result = vec4(mix(soft, textureLod(from, p, 0.0).rgb, 0.4), 1.0);              // the smooth way alone would blur it
  if (ring > 0.5) {
    float off = length(p - spot) * 320.0, soft_ = fwidth(off);
    float in_ = max(1.0 - smoothstep(1.2 - soft_, 1.2, abs(off - 9.0)), 1.0 - smoothstep(2.0 - soft_, 2.0, off));
    result.rgb = mix(result.rgb, vec3(1.0, 0.54, 0.165), in_);
  }
}
