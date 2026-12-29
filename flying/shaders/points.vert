#version 450
#extension GL_GOOGLE_include_directive : require
// The points of the drone's map over its camera's picture, where its lens would show them. ahead, right, up: of the camera; ahead.w: how
// much of its view is above the middle, a metre away; right.w: how much wider it is than high; up.w: how its lens bends that.
#include "points.glsl"
// size: of a dot 1 m away and at least, in halves of the height; then by how much, in m, they are in front
layout(set = 1, binding = 0) uniform Cloud { vec4 cloudFrom, eye, ahead, right, up, size; };
layout(location = 0) out vec2 at;
layout(location = 1) out vec3 colour;
void main() {
  vec3 place = pointOf(gl_VertexIndex / 6), to = place - eye.xyz; float far = dot(to, ahead.xyz);
  at = CORNERS[gl_VertexIndex % 6]; colour = pointColour(place, cloudFrom);
  gl_Position = vec4(0.0, 0.0, 2.0, 1.0);
  if (far < 0.05) return;
  vec2 p = vec2(dot(to, right.xyz), dot(to, up.xyz)) / (far * ahead.w); float off = length(p), bent = off;
  if (off > 2.0 * right.w) return;
  for (int k = 0; k < 6; k++) bent = off / (1.0 + up.w * bent * bent);
  p *= off > 0.0 ? bent / off : 1.0;
  gl_Position = vec4((p + at * max(size.x / far, size.y)) / vec2(right.w, 1.0), 0.04 / max(far - size.z * (1.0 + 0.2 * far), 0.041), 1.0);
}
