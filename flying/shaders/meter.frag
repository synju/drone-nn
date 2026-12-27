#version 450
// How long the drone's camera exposes: it looks at the middle of its last picture. most: as far as it can amplify.
layout(set = 2, binding = 0) uniform sampler2D picture;
layout(set = 2, binding = 1) uniform sampler2D before;
layout(set = 3, binding = 0) uniform Here { float pace, most; };
layout(location = 0) in vec2 at;
layout(location = 0) out vec4 result;
void main() {
  float old = texelFetch(before, ivec2(0), 0).r, sum = 0.0;
  if (!(old > 0.0) || old > 1e7) old = 1.0;
  for (int x = 0; x < 20; x++) for (int y = 0; y < 20; y++) {
    float v = dot(textureLod(picture, 0.12 + 0.76 * (vec2(x, y) + 0.5) / 20.0, 0.0).rgb, vec3(0.299, 0.587, 0.114));
    sum += min(v * old, 1.0);
  }
  result = vec4(clamp(old * pow(0.2353 / max(sum / 400.0, 0.0005), pace), 1e-4, most), 0.0, 0.0, 1.0);
}
