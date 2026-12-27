// SPDX-License-Identifier: MIT OR Apache-2.0
// Draws the picture of the browser machine with WebGL2 shaders: soft shade in corners and
// gaps, where little light gets in, and the coolant as a liquid:
//   drops and jets : capsules into a depth picture, smoothed until they join into one
//                    surface, then lit with refraction, reflection and foam
//   film           : a thin layer on table and work, moved on the GPU by gravity, by the
//                    turning table, by the jets and by the shape of the work
//   chute, pools   : streams down the bed, its side walls and its ledges, and water in the trough of the conveyor and the tank
// It only draws: where the drops are comes from sim_physics.js. Without WebGL2 or float
// targets `Water.able` is false and the page keeps the simple drops.
"use strict";

const SimWater = (() => {
  const FILM = 256, HALF = 110, GROUND = 64, JET_PARTS = 9, TAU = Math.PI * 2;
  const HEAD = "precision highp float;\nprecision highp int;\nprecision highp sampler2D;\n";

  const NOISE = `
float hash(vec2 p) { p = fract(p * vec2(123.34, 345.45)); p += dot(p, p + 34.345); return fract(p.x * p.y); }
uniform sampler2D grain;                                          // random numbers, blended by the texture unit
float noise(vec2 p) { vec2 i = floor(p), f = fract(p); return texture(grain, (i + f * f * (3.0 - 2.0 * f) + 0.5) / 256.0).r; }
float fbm(vec2 p) { return noise(p) * 0.55 + noise(p * 2.13 + 7.7) * 0.3 + noise(p * 4.41 + 3.1) * 0.15; }
`;

  // One drop or piece of a jet: a capsule from a to b, turned to the eye.
  const CAPSULE_V = HEAD + `
in vec3 position; in vec4 a; in vec4 b;
uniform mat4 view, proj;
out vec2 q; out float hl, rad, foam, lean; out vec3 mid, eye, up;
void main() {
  vec3 p = (view * vec4(a.xyz, 1.0)).xyz, s = (view * vec4(b.xyz, 1.0)).xyz, d = s - p;
  mid = (p + s) * 0.5; eye = normalize(-mid); rad = a.w; foam = b.w;
  vec3 side = cross(d, eye); float l = length(side);
  side = l > 1e-3 ? side / l : normalize(cross(vec3(0.0, 1.0, 0.0), eye));
  up = cross(eye, side); hl = abs(dot(d, up)) * 0.5; lean = dot(d, eye) * 0.5 * sign(dot(d, up) + 1e-9);
  q = vec2(position.x * rad, position.y * (hl + rad));
  gl_Position = proj * vec4(mid + side * q.x + up * q.y + eye * rad, 1.0);
}`;
  const CAPSULE_F = HEAD + `
in vec2 q; in float hl, rad, foam, lean; in vec3 mid, eye, up;
uniform mat4 proj; uniform sampler2D depthMap; uniform vec2 size; uniform float near, far; uniform int thick;
out vec4 o;
void main() {
  float y = q.y - clamp(q.y, -hl, hl), h2 = rad * rad - q.x * q.x - y * y;
  if (h2 <= 0.0) discard;
  float h = sqrt(h2), along = hl > 1e-3 ? clamp(q.y / hl, -1.0, 1.0) : 0.0;
  vec3 side = cross(up, eye), p = mid + side * q.x + up * q.y + eye * (h + lean * along);
  float z = texture(depthMap, gl_FragCoord.xy / size).r * 2.0 - 1.0;
  float scene = 2.0 * near * far / (far + near - z * (far - near));
  if (-p.z > scene + 0.4) discard;
  if (thick == 1) { o = vec4(2.0 * h, foam * 2.0 * h, 0.0, 1.0); gl_FragDepth = 0.5; return; }
  vec4 c = proj * vec4(p, 1.0);
  gl_FragDepth = c.z / c.w * 0.5 + 0.5;
  o = vec4(-p.z, foam, 0.0, 1.0);
}`;

  const SCREEN_V = HEAD + `in vec3 position; out vec2 uv; void main() { uv = position.xy * 0.5 + 0.5; gl_Position = vec4(position.xy, 0.0, 1.0); }`;

  // Smooths the depth along one direction, but never across a step.
  const SMOOTH_F = HEAD + `
in vec2 uv; uniform sampler2D map; uniform ivec2 dir; uniform float reach, step_; out vec4 o;
void main() {
  ivec2 at = ivec2(gl_FragCoord.xy), top = textureSize(map, 0) - 1;
  vec4 c = texelFetch(map, at, 0);
  if (c.r <= 0.0) { o = vec4(0.0); return; }
  float r = clamp(reach / c.r, 1.0, 11.0), sum = 1.0, z = c.r, f = c.g; int n = int(ceil(r));
  for (int i = 1; i <= n; ++i) for (int s = -1; s <= 1; s += 2) {
    vec4 t = texelFetch(map, clamp(at + dir * i * s, ivec2(0), top), 0);
    if (t.r <= 0.0 || abs(t.r - c.r) > step_) continue;
    float w = exp(-2.0 * float(i * i) / (r * r));
    sum += w; z += t.r * w; f += t.g * w;
  }
  o = vec4(z / sum, f / sum, 0.0, 1.0);
}`;

  // The film on the table: thickness, foam and flow, in the table's own frame.
  const FILM_F = HEAD + NOISE + `
in vec2 uv; uniform sampler2D prev, ground; uniform vec2 pull, tip; uniform float turn, flow, dt, time, reach; out vec4 o;
const float SIZE = ${(2 * HALF).toFixed(1)};
float level(vec2 u) { return max(texture(ground, u).r, 0.0) + texture(prev, u).r; }
void main() {
  vec2 p = (uv - 0.5) * SIZE, e = vec2(1.5 / SIZE, 0.0);
  vec2 slope = vec2(level(uv + e.xy) - level(uv - e.xy), level(uv + e.yx) - level(uv - e.yx)) / 3.0;
  float d = distance(p, tip), near_ = exp(-d * d / 900.0);
  vec2 u = pull * 0.05 + turn * turn * p * 0.02 - slope * 260.0 + flow * near_ * (p - tip) / max(d, 1.0) * 420.0;
  u += (vec2(noise(p * 0.12 + time), noise(p * 0.12 + 31.0 - time)) - 0.5) * 60.0 * flow;
  float l = length(u); if (l > 900.0) u *= 900.0 / l;
  vec4 c = texture(prev, uv - u * dt / SIZE);
  float hit = flow * smoothstep(9.0, 0.0, abs(d - reach)) * (0.5 + noise(p * 0.5 + time * 9.0));
  float h = c.r + hit * 14.0 * dt;
  h -= max(h - 0.05, 0.0) * dt * (0.7 + min(l, 900.0) * 0.004) + 0.004 * dt * (1.0 + abs(turn));
  float f = c.g * exp(-1.3 * dt) + (hit * 5.0 + flow * near_ * 1.2 + min(length(slope), 2.0) * h * 0.6) * dt;
  float on = step(length(p), 100.0);
  o = vec4(clamp(h, 0.0, 2.5) * on, clamp(f, 0.0, 1.0) * on, mix(c.ba, u, min(1.0, dt * 8.0)));
}`;

  // How much of the light from all round is kept out by what is near: 1 in the open.
  const SHADE_F = HEAD + `
in vec2 uv; uniform sampler2D depthMap; uniform vec4 lens; uniform vec2 size; uniform float zoom; out vec4 o;    // lens: the projection the other way round
vec3 viewAt(vec2 u) { float z = lens.w / (1.0 - 2.0 * texture(depthMap, u).r - lens.z); return vec3((u * 2.0 - 1.0) * lens.xy * -z, z); }
void main() {
  float d = texture(depthMap, uv).r;
  if (d >= 1.0) { o = vec4(1.0, 6e4, 0.0, 1.0); return; }      // half floats end at 65504: more is infinite, and black blocks on some cards
  vec2 e = 1.0 / size; vec3 p = viewAt(uv);
  vec3 r = viewAt(uv + vec2(e.x, 0.0)) - p, l = p - viewAt(uv - vec2(e.x, 0.0)), t = viewAt(uv + vec2(0.0, e.y)) - p, b = p - viewAt(uv - vec2(0.0, e.y));
  vec3 n = normalize(cross(dot(r, r) < dot(l, l) ? r : l, dot(t, t) < dot(b, b) ? t : b));
  ivec2 c = ivec2(gl_FragCoord.xy) & 3; float turn = float((c.x * 4 + c.y * 9 + c.x * c.y * 3) & 15) / 16.0 * 6.2832, sum = 0.0;
  for (int k = 0; k < 2; ++k) {                                   // corners of 40 mm, and the hollows between parts
    float R = k == 0 ? 40.0 : 190.0, wide = min(R * zoom / -p.z, 0.16), part = 0.0;
    for (int i = 0; i < 6; ++i) {
      float f = (float(i) + 0.6) / 6.0, a = turn + float(i) * 2.399963 + float(k);
      vec3 v = viewAt(uv + vec2(cos(a) * size.y / size.x, sin(a)) * wide * sqrt(f)) - p;
      float s = dot(v, v), up = dot(v, n) - 0.0015 * -p.z;
      part += max(0.0, up) / sqrt(s + 1.0) * pow(max(0.0, 1.0 - s / (R * R)), 2.0);
    }
    sum += part / 6.0 * (k == 0 ? 1.5 : 1.9);
  }
  o = vec4(clamp(1.0 - sum, 0.12, 1.0), -p.z, 0.0, 1.0);
}`;
  // Evens out the grain of that over 4 x 4 pixels, but not across an edge.
  const EVEN_F = HEAD + `
in vec2 uv; uniform sampler2D map; out vec4 o;
void main() {
  ivec2 at = ivec2(gl_FragCoord.xy), top = textureSize(map, 0) - 1; float z = texelFetch(map, at, 0).g, sum = 0.0, n = 0.0;
  for (int j = -2; j < 2; ++j) for (int i = -2; i < 2; ++i) {
    vec2 t = texelFetch(map, clamp(at + ivec2(i, j), ivec2(0), top), 0).rg; float w = 1.0 / (1.0 + 400.0 * abs(t.g - z) / z);
    sum += t.r * w; n += w;
  }
  o = vec4(sum / n, z, 0.0, 1.0);
}`;

  const FINAL_F = HEAD + NOISE + `
in vec2 uv; out vec4 o;
uniform sampler2D color, depthMap, fluid, thickness, film, ground, shade; uniform vec4 lens;
uniform mat4 view, proj, invProj, invView, invWork;
uniform vec3 eye, sun, tip; uniform vec4 tray, tank;             // x half width, y from, y to, level
uniform vec3 fall;                                                // height at y = 0, slope, half width
uniform vec2 slide;                                               // where the ledges begin, how steeply they fall inwards
uniform vec4 bed;                                                 // side walls, rim, height of the ledges, their slope
uniform vec2 size; uniform float time, flow, chute, reach, base; uniform int on;

vec3 lin(vec3 c) { return pow(c, vec3(2.2)); }
// The shade is worked out for every second pixel. Between them counts the one at the same depth.
float open_(vec2 u, vec3 c) {
  vec2 n = vec2(textureSize(shade, 0)), at = u * n - 0.5; ivec2 i = ivec2(floor(at)), top = ivec2(n) - 1; vec2 f = at - vec2(i);
  float z = lens.w / (2.0 * texture(depthMap, u).r - 1.0 + lens.z), sum = 0.0, all = 1e-5;
  for (int k = 0; k < 4; ++k) {
    ivec2 q = ivec2(k & 1, k >> 1); vec2 t = texelFetch(shade, clamp(i + q, ivec2(0), top), 0).rg, g = mix(1.0 - f, f, vec2(q));
    float w = (g.x * g.y + 0.001) / (1.0 + 400.0 * abs(t.g - z) / max(z, 1.0)); sum += t.r * w; all += w;
  }
  return mix(sum / all, 1.0, smoothstep(0.55, 1.0, max(c.r, max(c.g, c.b))) * 0.6);                             // less on what is in full light
}
vec3 behind(vec2 u) { u = clamp(u, vec2(0.001), vec2(0.999)); vec3 c = lin(texture(color, u).rgb); return c * open_(u, c); }
vec3 viewAt(vec2 u, float d) { vec4 p = invProj * vec4(vec3(u, d) * 2.0 - 1.0, 1.0); return p.xyz / p.w; }
vec3 worldAt(vec2 u) { return (invView * vec4(viewAt(u, texture(depthMap, u).r), 1.0)).xyz; }
vec3 ray(vec2 u) { vec3 v = viewAt(u, 0.5); return v / -v.z; }

// What the liquid mirrors: first what is on the picture, else lamps, windows and floor.
vec3 room(vec3 r) {
  vec3 c = mix(vec3(0.34, 0.36, 0.35), vec3(0.62, 0.66, 0.68), smoothstep(-0.3, 0.5, r.z));
  if (r.z > 0.05) { vec2 q = r.xy / r.z; c += 1.6 * smoothstep(0.5, 0.35, abs(fract(q.x * 0.55 + 0.3) - 0.5)) * smoothstep(0.22, 0.1, abs(fract(q.y * 0.45) - 0.5)); }
  return c + 0.9 * smoothstep(0.55, 0.8, r.y) * smoothstep(0.5, 0.1, abs(r.z - 0.25));
}
vec3 mirror(vec3 p, vec3 n) {
  vec3 r = reflect(normalize(p - eye), n), q = p + r * 3.0;
  float s = 6.0;
  for (int i = 0; i < 8; ++i) {
    q += r * s; s *= 1.7;
    vec4 c = proj * view * vec4(q, 1.0); vec2 u = c.xy / c.w * 0.5 + 0.5;
    if (c.w <= 0.0 || u.x < 0.0 || u.y < 0.0 || u.x > 1.0 || u.y > 1.0) break;
    float gap = -viewAt(u, texture(depthMap, u).r).z - c.w;
    if (gap < 0.0 && gap > -s * 1.5 - 4.0) { vec2 b = smoothstep(vec2(0.0), vec2(0.08), u) * smoothstep(vec2(1.0), vec2(0.92), u); return mix(room(r), behind(u), b.x * b.y); }
  }
  return room(r);
}
float glint(vec3 p, vec3 n, float sharp) { return pow(max(dot(n, normalize(sun + normalize(eye - p))), 0.0), sharp); }
float fresnel(vec3 p, vec3 n) { return 0.02 + 0.98 * pow(1.0 - clamp(dot(n, normalize(eye - p)), 0.0, 1.0), 5.0); }
// Emulsion: light goes in, comes back white with a touch of green.
const vec3 MILK = vec3(0.70, 0.80, 0.75);
vec3 liquid(vec3 p, vec3 n, vec3 through, float deep, float foam) {
  vec3 body = MILK * (0.45 + 0.55 * clamp(dot(n, sun) * 0.5 + 0.5, 0.0, 1.0));
  vec3 c = mix(body, through * exp(-vec3(0.05, 0.018, 0.028) * deep), exp(-0.055 * deep));
  c = mix(c, vec3(0.88, 0.92, 0.90) * (0.55 + 0.45 * max(dot(n, sun), 0.0)), foam);
  return mix(c, mirror(p, n), fresnel(p, n) * (1.0 - 0.6 * foam)) + vec3(1.0, 0.97, 0.9) * glint(p, n, 260.0) * 2.2 * (1.0 - foam);
}
vec3 bump(vec3 n, vec2 g) { vec3 t = normalize(abs(n.z) < 0.9 ? cross(vec3(0, 0, 1), n) : vec3(1, 0, 0)); t = normalize(t - n * dot(t, n)); return normalize(n - t * g.x - cross(n, t) * g.y); }
vec2 shift(vec3 n, vec3 flat_, float k, float z) { return ((mat3(view) * (n - flat_)).xy) * k / max(z, 50.0); }

float waves(vec2 p) {
  float h = fbm(p * 0.045 + vec2(time * 0.5, -time * 0.9)) * 5.0 + noise(p * 0.16 - time * 1.7) * 1.1;
  for (int k = 0; k < 3; ++k) {                                   // rings where drops fall in
    vec2 g = p / 46.0 + float(k) * 0.37, i = floor(g), f = fract(g) - 0.5; float t = fract(time * 1.1 + hash(i + float(k) * 9.1)), d = length(f - (vec2(hash(i + 3.3), hash(i + 5.7)) - 0.5) * 0.4);
    h += flow * sin((d - t * 0.5) * 70.0) * exp(-abs(d - t * 0.5) * 22.0) * (1.0 - t) * 0.7;
  }
  return h;
}
// Streams on a face: q is across and along them, downwards, in mm.
float streak(vec2 q, float spread) {
  return smoothstep(0.72 - 0.42 * spread, 0.95 - 0.3 * spread, fbm(vec2(q.x * 0.045, q.y * 0.004 - time * 0.25)) + 0.12 * noise(vec2(q.x * 0.11, q.y * 0.035 - time * 9.0)));
}
bool pool(vec4 box, vec3 p, inout vec3 c) {
  vec3 way = p - eye; float k = (box.w - eye.z) / way.z;
  if (k <= 0.0 || k >= 1.0) return false;
  vec3 q = eye + way * k;
  if (abs(q.x) > box.x || q.y < box.y || q.y > box.z) return false;
  float e = 1.2; vec2 g = vec2(waves(q.xy + vec2(e, 0)) - waves(q.xy - vec2(e, 0)), waves(q.xy + vec2(0, e)) - waves(q.xy - vec2(0, e))) / (2.0 * e);
  vec3 n = normalize(vec3(-g * (0.35 + 0.65 * flow), 1.0));
  float deep = distance(p, q), edge = min(min(box.x - abs(q.x), q.y - box.y), box.z - q.y);
  float foam = clamp(smoothstep(9.0, 0.0, edge) * 0.5 + smoothstep(0.62, 0.8, fbm(q.xy * 0.03 + vec2(0.0, time * 0.12))) * (0.25 + 0.5 * flow), 0.0, 1.0) * (0.5 + 0.5 * noise(q.xy * 0.55));
  c = liquid(q, n, behind(uv + shift(n, vec3(0, 0, 1), 24.0, distance(q, eye))), deep, foam);
  return true;
}

void main() {
  vec3 c = texture(color, uv).rgb;
  o = vec4(c, 1.0);
  c = lin(c); c *= open_(uv, c);
  if (on == 0) { o.rgb = pow(max(c, 0.0), vec3(1.0 / 2.2)); return; }
  float d0 = texture(depthMap, uv).r; bool wetHere = false;
  vec3 p = worldAt(uv);
  // Only what coolant can reach is looked at more closely.
  bool near_ = d0 < 1.0 && abs(p.x) < bed.y && p.y > -332.0 && p.y < 362.0 && p.z < tip.z + base;
  if (d0 < 1.0 && (pool(tray, p, c) || pool(tank, p, c))) wetHere = true;
  else if (near_) {
    vec2 px = 1.0 / size;                                          // the flatter side of each pixel gives the face
    vec3 r = worldAt(uv + vec2(px.x, 0)) - p, l = p - worldAt(uv - vec2(px.x, 0)), t = worldAt(uv + vec2(0, px.y)) - p, b = p - worldAt(uv - vec2(0, px.y));
    vec3 n = normalize(cross(dot(r, r) < dot(l, l) ? r : l, dot(t, t) < dot(b, b) ? t : b));
    {
      vec3 w = (invWork * vec4(p, 1.0)).xyz;
      float z = distance(p, eye);
      if (length(w.xy) < 101.0 && w.z > -26.0 && w.z < 64.0) {
        vec2 u = w.xy / ${(2 * HALF).toFixed(1)} + 0.5; vec4 f = texture(film, u);
        float top = max(texture(ground, u).r, 0.0); vec3 m = normalize(mat3(invWork) * n);
        if (w.z < top + 1.6 && f.r > 0.004) {
          bool face = m.z > 0.6; vec2 g;
          float e = 1.0 / ${FILM.toFixed(1)}, much = smoothstep(0.004, 0.35, f.r);
          if (face) {
            vec2 a = w.xy - f.ba * fract(time) * 0.08, a2 = w.xy - f.ba * fract(time + 0.5) * 0.08; float k = abs(fract(time) * 2.0 - 1.0);
            #define R(q) mix(fbm((a + q) * 0.32), fbm((a2 + q) * 0.32 + 5.0), k)
            g = vec2(texture(film, u + vec2(e, 0)).r - texture(film, u - vec2(e, 0)).r, texture(film, u + vec2(0, e)).r - texture(film, u - vec2(0, e)).r) * 0.55
              + vec2(R(vec2(0.7, 0)) - R(vec2(-0.7, 0)), R(vec2(0, 0.7)) - R(vec2(0, -0.7))) * 1.5 * much;
          } else {                                                // down the sides
            float s = dot(w.xy, vec2(-m.y, m.x)), run = w.z * 0.1 + time * 5.0;
            #define S(x) smoothstep(0.42, 0.75, fbm(vec2(x * 0.21, run * 0.5)))
            g = vec2(S(s + 0.6) - S(s - 0.6), 0.25 * (noise(vec2(s * 0.3, run * 2.0)) - 0.5)) * 1.1; much *= 0.3 + 0.7 * S(s);
          }
          vec3 nn = bump(n, g);
          float foam = face ? f.g * smoothstep(0.35, 0.75, fbm(w.xy * 0.42 - f.ba * time * 0.004)) : 0.15 * much;
          c = mix(c, liquid(p, nn, behind(uv + shift(nn, n, 7.0, z)) * 0.88, 5.0 * f.r + 0.5, foam), much);
          wetHere = true;
        }
      }
      // The turning tool wears a skin of coolant.
      float rt = distance(p.xy, tip.xy);
      if (!wetHere && flow > 0.01 && rt < reach + 14.0 && p.z > tip.z - 1.0 && p.z < tip.z + min(base, reach * 2.0 + 26.0)) {
        float a = atan(p.y - tip.y, p.x - tip.x) * 3.0 + time * 23.0, h = fbm(vec2(a, p.z * 0.17 + time * 7.0));
        vec3 nn = bump(n, vec2(noise(vec2(a * 2.0, p.z * 0.3)) - 0.5, h - 0.5) * 0.9);
        c = mix(c, liquid(p, nn, behind(uv + shift(nn, n, 6.0, z)), 2.5, 0.12 * h), flow * smoothstep(0.3, 0.6, h) * 0.85);
        wetHere = true;
      }
      // Streams down the bed to the conveyor.
      if (!wetHere && chute > 0.005 && abs(p.x) < fall.z && p.y > -192.0 && p.y < 330.0 && abs(p.z - fall.x - p.y * fall.y) < 3.0) {
        float bend = (noise(vec2(p.y * 0.012, 3.0)) - 0.5) * 60.0 + (noise(vec2(p.y * 0.035, time * 0.4)) - 0.5) * 16.0, x = p.x + bend, run = p.y * 0.035 + time * 9.0;
        float spread = exp(-pow(p.x / 130.0, 2.0)) * smoothstep(330.0, 90.0, p.y) * chute;
        #define C(dx, dy) smoothstep(0.72 - 0.42 * spread, 0.95 - 0.3 * spread, fbm(vec2((x + dx) * 0.045, (p.y + dy) * 0.004 + time * 0.25)) + 0.12 * noise(vec2((x + dx) * 0.11, run + dy * 0.035)))
        float h = C(0.0, 0.0);
        if (h > 0.01) {
          vec3 nn = bump(n, vec2(C(1.5, 0.0) - C(-1.5, 0.0), (C(0.0, 3.0) - C(0.0, -3.0)) * 0.6 + (noise(vec2(x * 0.08, run * 2.2)) - 0.5) * 0.22));
          c = mix(c, liquid(p, nn, behind(uv + shift(nn, n, 9.0, z)) * 0.92, 7.0 * h, smoothstep(0.55, 0.85, fbm(vec2(x * 0.09, run))) * 0.55 * h), h);
          wetHere = true;
        }
      }
      // What hits the walls runs down them, and on the ledges to the rim and the conveyor.
      if (!wetHere && chute > 0.005) {
        float ax = abs(p.x), spread = 0.0; vec2 q = vec2(0.0);
        if (abs(n.x) > 0.7 && abs(ax - bed.x) < 4.0 && p.z < tip.z + 60.0) {
          q = vec2(p.y + (noise(vec2(p.z * 0.02, 9.0)) - 0.5) * 24.0, -p.z); spread = exp(-pow((p.y - tip.y) / 150.0, 2.0)) * smoothstep(tip.z + 60.0, tip.z - 40.0, p.z);
        } else if (abs(n.y) > 0.7 && p.y > 326.0 && ax < bed.x && p.z < tip.z + 60.0) {
          q = vec2(p.x + (noise(vec2(p.z * 0.02, 4.0)) - 0.5) * 24.0, -p.z); spread = 0.8 * exp(-pow((p.x - tip.x) / 150.0, 2.0)) * smoothstep(tip.z + 60.0, tip.z - 40.0, p.z);
        } else if (n.z > 0.5 && ax > slide.x && p.y < 92.0 && abs(p.y) > 60.0 && abs(p.z - bed.z - 3.0 - min(p.y + 62.0, 0.0) * bed.w - (ax - slide.x) * slide.y) < 4.0) {
          bool rim = p.y < -296.0;                                  // along the front it runs inwards
          vec2 way = normalize(p.y > 0.0 ? vec2(1.0, 0.0) : vec2(slide.y, bed.w)), at = vec2(ax, p.y);
          q = rim ? vec2(p.y * 1.6, -ax) : vec2(dot(at, vec2(way.y, -way.x)) + (noise(at.yx * 0.02) - 0.5) * 24.0, -dot(at, way)); spread = rim ? 1.0 : 0.75 * smoothstep(420.0, 220.0, ax);
        } else if (n.z > 0.4 && ax < slide.x + 1.0 && ax > 110.0 && p.y < 62.0 && abs(n.x) > 0.3) {      // slides that close the bed in to the trough
          vec2 way = normalize(vec2(-n.x * sign(p.x), -n.y)), at = vec2(ax, p.y);
          q = vec2(dot(at, vec2(way.y, -way.x)) + (noise(at * 0.02) - 0.5) * 20.0, -dot(at, way)); spread = 0.8;
        }
        float h = spread > 0.02 ? streak(q, spread * chute) * min(1.0, spread * 3.0) : 0.0;
        if (h > 0.01) {
          vec3 nn = bump(n, vec2(streak(q + vec2(1.5, 0.0), spread * chute) - streak(q - vec2(1.5, 0.0), spread * chute), (noise(vec2(q.x * 0.08, q.y * 0.077 - time * 19.0)) - 0.5) * 0.2));
          c = mix(c, liquid(p, nn, behind(uv + shift(nn, n, 7.0, z)) * 0.92, 5.0 * h, smoothstep(0.55, 0.85, fbm(vec2(q.x * 0.09, q.y * 0.035 - time * 9.0))) * 0.5 * h), h);
        }
      }
    }
  }
  // Drops, jets and splashes in front of all that.
  vec2 th = texture(thickness, uv).rg;
  if (th.r > 0.02) {
    ivec2 fs = textureSize(fluid, 0); vec2 at = uv * vec2(fs) - 0.5; ivec2 i0 = ivec2(floor(at)); vec2 k = fract(at);
    float z = 0.0, sum = 0.0;
    for (int j = 0; j < 4; ++j) { ivec2 q = ivec2(j & 1, j >> 1); float t = texelFetch(fluid, clamp(i0 + q, ivec2(0), fs - 1), 0).r, w = (q.x == 1 ? k.x : 1.0 - k.x) * (q.y == 1 ? k.y : 1.0 - k.y); if (t > 0.0) { z += t * w; sum += w; } }
    if (sum > 0.0) {
      z /= sum;
      vec2 e = 1.0 / vec2(fs); vec3 v = ray(uv) * z;
      #define F(q) texelFetch(fluid, clamp(ivec2((uv + (q) * e) * vec2(fs)), ivec2(0), fs - 1), 0).r
      float r = F(vec2(1, 0)), l = F(vec2(-1, 0)), t = F(vec2(0, 1)), b = F(vec2(0, -1)), lim = 6.0;
      vec3 dx = r > 0.0 && (abs(r - z) < abs(l - z) || l <= 0.0) && abs(r - z) < lim ? ray(uv + vec2(e.x, 0)) * r - v : l > 0.0 && abs(l - z) < lim ? v - ray(uv - vec2(e.x, 0)) * l : vec3(e.x * z * 0.5, 0, 0);
      vec3 dy = t > 0.0 && (abs(t - z) < abs(b - z) || b <= 0.0) && abs(t - z) < lim ? ray(uv + vec2(0, e.y)) * t - v : b > 0.0 && abs(b - z) < lim ? v - ray(uv - vec2(0, e.y)) * b : vec3(0, e.y * z * 0.5, 0);
      vec3 nv = normalize(cross(dx, dy)), n = normalize(mat3(invView) * nv), q = (invView * vec4(v, 1.0)).xyz;
      float foam = clamp(th.g / th.r, 0.0, 1.0) * smoothstep(0.25, 0.8, noise(q.xy * 0.8 + q.z * 0.6) + th.r * 0.03);
      vec3 through = c;                                            // bent more, the thicker it is
      vec2 bent = uv - nv.xy * min(th.r, 12.0) * 1.1 / max(z, 50.0) * vec2(size.y / size.x, 1.0);
      through = mix(c, behind(bent), 0.75);
      c = mix(c, liquid(q, n, through, th.r * 1.4, foam * 0.75), smoothstep(0.02, 0.7, th.r) * min(1.0, sum * 1.5));
    }
  }
  o = vec4(pow(max(c, 0.0), vec3(1.0 / 2.2)), 1.0);
}`;

  class Water {
    static able(renderer) { return renderer.capabilities.isWebGL2 && !!renderer.extensions.get("EXT_color_buffer_float"); }

    constructor(renderer, mill, flying, sun) {
      Object.assign(this, { renderer, mill, flying, sun, on: true, time: 0, flow: 0, chute: 0, level: 0 });
      const raw = (vertexShader, fragmentShader, uniforms, more) => new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, vertexShader, fragmentShader, uniforms: Object.fromEntries(Object.entries(uniforms).map(([k, value]) => [k, { value }])), depthTest: false, depthWrite: false, ...more });
      const M4 = () => new THREE.Matrix4(), V2 = () => new THREE.Vector2(), V3 = () => new THREE.Vector3(), V4 = () => new THREE.Vector4();
      const rnd = new Uint8Array(256 * 256 * 4); let seed = 1;
      for (let i = 0; i < rnd.length; ++i) { seed = (seed * 16807) % 2147483647; rnd[i] = seed >> 8; }
      const grain = new THREE.DataTexture(rnd, 256, 256, THREE.RGBAFormat); grain.wrapS = grain.wrapT = THREE.RepeatWrapping; grain.minFilter = grain.magFilter = THREE.LinearFilter; grain.needsUpdate = true;
      const caps = { view: M4(), proj: M4(), depthMap: null, size: V2(), near: 1, far: 1 };
      this.front = raw(CAPSULE_V, CAPSULE_F, { ...caps, thick: 0 }, { depthTest: true, depthWrite: true, side: THREE.DoubleSide });
      this.sum = raw(CAPSULE_V, CAPSULE_F, { ...caps, view: M4(), proj: M4(), size: V2(), thick: 1 }, { transparent: true, blending: THREE.CustomBlending, blendEquation: THREE.AddEquation, blendSrc: THREE.OneFactor, blendDst: THREE.OneFactor, side: THREE.DoubleSide });
      this.smooth = raw(SCREEN_V, SMOOTH_F, { map: null, dir: [1, 0], reach: 1, step_: 7 });
      this.layer = raw(SCREEN_V, FILM_F, { grain, prev: null, ground: null, pull: V2(), tip: V2(), turn: 0, flow: 0, dt: 0, time: 0, reach: 5 });
      this.dark = raw(SCREEN_V, SHADE_F, { depthMap: null, lens: new THREE.Vector4(), size: V2(), zoom: 1 }); this.even = raw(SCREEN_V, EVEN_F, { map: null });
      this.final = raw(SCREEN_V, FINAL_F, { grain, color: null, shade: null, lens: this.dark.uniforms.lens.value, depthMap: null, fluid: null, thickness: null, film: null, ground: null, view: M4(), proj: M4(), invProj: M4(), invView: M4(), invWork: M4(), eye: V3(), sun: V3(), tip: V3(),
        tray: V4(), tank: V4(), fall: V3(), slide: V2(), bed: V4(), size: V2(), time: 0, flow: 0, chute: 0, reach: 5, base: 50, on: 1 });

      const most = flying.drops.n + SimPhysics.NOZZLES * JET_PARTS;
      this.a = new THREE.InstancedBufferAttribute(new Float32Array(most * 4), 4).setUsage(THREE.DynamicDrawUsage);
      this.b = new THREE.InstancedBufferAttribute(new Float32Array(most * 4), 4).setUsage(THREE.DynamicDrawUsage);
      const quad = [-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, -1, 0, 1, 1, 0, -1, 1, 0];
      this.geo = new THREE.InstancedBufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute(quad, 3)).setAttribute("a", this.a).setAttribute("b", this.b);
      const alone = (geo, mat) => { const m = new THREE.Mesh(geo, mat), s = new THREE.Scene(); m.frustumCulled = false; s.add(m); return { s, m }; };
      this.capsules = alone(this.geo, this.front);
      this.screen = alone(new THREE.BufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute(quad, 3)), this.final);
      this.flat = new THREE.Camera();

      const target = (type, filter, depth) => new THREE.WebGLRenderTarget(4, 4, { type, minFilter: filter, magFilter: filter, format: THREE.RGBAFormat, depthBuffer: !!depth, stencilBuffer: false, generateMipmaps: false });
      this.picture = new THREE.WebGLMultisampleRenderTarget(4, 4, { minFilter: THREE.LinearFilter, magFilter: THREE.LinearFilter, format: THREE.RGBAFormat, encoding: THREE.sRGBEncoding, generateMipmaps: false, stencilBuffer: false });
      this.picture.depthTexture = new THREE.DepthTexture(4, 4, THREE.UnsignedIntType);
      this.fluid = [target(THREE.FloatType, THREE.NearestFilter, true), target(THREE.FloatType, THREE.NearestFilter)];
      this.thick = target(THREE.HalfFloatType, THREE.LinearFilter);
      this.shade = [target(THREE.HalfFloatType, THREE.NearestFilter), target(THREE.HalfFloatType, THREE.LinearFilter)];
      this.film = [target(THREE.HalfFloatType, THREE.LinearFilter), target(THREE.HalfFloatType, THREE.LinearFilter)];
      for (const f of this.film) f.setSize(FILM, FILM);
      this.heights = new Float32Array(GROUND * GROUND * 4);
      this.ground = new THREE.DataTexture(this.heights, GROUND, GROUND, THREE.RGBAFormat, THREE.FloatType);
      const soft = renderer.extensions.get("OES_texture_float_linear"); this.ground.minFilter = this.ground.magFilter = soft ? THREE.LinearFilter : THREE.NearestFilter;
      this.nextGround = 0; this.size = V2(); this.inv = M4(); this.v = V3(); this.clear();
    }

    /** Dry again: a new machine or a new workpiece. */
    clear() {
      const r = this.renderer, was = r.getRenderTarget();
      for (const f of this.film) { r.setRenderTarget(f); r.setClearColor(0, 0); r.clear(); }
      r.setRenderTarget(was); this.chute = 0; this.level = 0;
    }

    pass(material, to) {
      this.screen.m.material = material;
      this.renderer.setRenderTarget(to); this.renderer.render(this.screen.s, this.flat);
    }

    /** Fills the capsules from the drops and the jets. */
    gather() {
      const { mill, flying } = this, d = flying.drops, A = this.a.array, B = this.b.array, tip = mill.tipWorld;
      let n = 0;
      const put = (x, y, z, r, X, Y, Z, foam) => { A[n] = x; A[n + 1] = y; A[n + 2] = z; A[n + 3] = r; B[n] = X; B[n + 1] = Y; B[n + 2] = Z; B[n + 3] = foam; n += 4; };
      for (let i = 0; i < d.n; ++i) {
        const s = d.state[i];
        if (!s) continue;
        const o = 3 * i, x = d.p[o], y = d.p[o + 1], z = d.p[o + 2], u = d.v[o], v = d.v[o + 1], w = d.v[o + 2];
        const k = s === 3 ? 0.012 : Math.min(0.0028, 9 / (Math.hypot(u, v, w) || 1));
        put(x - u * k, y - v * k, z - w * k, s === 1 ? 0.8 : s === 3 ? 2.1 + (i % 5) * 0.4 : 0.45 + (i % 9) * 0.13, x, y, z, s === 1 ? 0.05 : s === 3 ? 0.35 : 0.45);
      }
      if (flying.jetOn) {
        const N = SimPhysics.NOZZLES, r = mill.held ? Math.min(mill.held.solids[0].r, 24) : 3, t = this.time * 38;
        for (let j = 0; j < N; ++j) {
          const a = (j + 0.5) / N * TAU, c = Math.cos(a), s = Math.sin(a), R = SimPhysics.NOSE.r, top = mill.gaugeNow + SimPhysics.NOSE.z, end = 4 + r;
          const at = (f) => { const q = R + (r - R) * f, wob = f * f * 0.9; return [tip.x + c * q + Math.sin(t + f * 21 + j) * wob, tip.y + s * q + Math.cos(t * 1.3 + f * 17 + j * 2) * wob, tip.z + top + (end - top) * f - 14 * f * (1 - f) * 0.2]; };
          let p = at(0);
          for (let k = 1; k <= JET_PARTS; ++k) { const q = at(k / JET_PARTS); put(...p, 1.0 + 0.45 * k / JET_PARTS + 0.18 * Math.sin(t * 1.7 + k * 2.1 + j), ...q, 0.04 + 0.2 * (k / JET_PARTS) ** 3); p = q; }
        }
      }
      this.geo.instanceCount = n / 4;
      this.a.needsUpdate = this.b.needsUpdate = true;
      return n / 4;
    }

    /** Draws `scene`; `wet`: with the coolant in it. `dt` in seconds. */
    render(scene, camera, dt, s, wet = true) {
      const { renderer: r, mill, final } = this, u = final.uniforms, tip = mill.tipWorld;
      r.getDrawingBufferSize(this.size);
      const W = this.size.x, H = this.size.y, half = r.getPixelRatio() > 1.3 ? 0.5 : 0.7, w = Math.ceil(W * half), h = Math.ceil(H * half);
      if (this.picture.width !== W || this.picture.height !== H) { this.picture.setSize(W, H); for (const f of [...this.fluid, this.thick]) f.setSize(w, h); for (const f of this.shade) f.setSize(Math.ceil(w / 2), Math.ceil(h / 2)); }
      dt = Math.min(dt, 0.05); this.time = (this.time + dt) % 1000;
      const jets = wet && !!this.flying.jetOn, ease = (from, to, sec) => from + (to - from) * Math.min(1, dt / sec);
      this.flow = ease(this.flow, jets ? 1 : 0, 0.12); this.chute = ease(this.chute, jets ? 1 : 0, jets ? 1.2 : 3.5); this.level = ease(this.level, jets ? 1 : 0.25 * Math.min(1, this.level * 4), 6);

      // The scene, without the simple drops.
      const f = this.flying, was = [f.dropMesh.visible, f.jets.map((j) => j.visible)];
      f.dropMesh.visible = false; f.jets.forEach((j) => { j.visible = false; });
      if (this.tankMesh) this.tankMesh.visible = false;
      r.setRenderTarget(this.picture); r.render(scene, camera);
      f.dropMesh.visible = was[0]; f.jets.forEach((j, i) => { j.visible = was[1][i]; });
      if (this.tankMesh) this.tankMesh.visible = true;

      const auto = r.autoClear, shadows = r.shadowMap.autoUpdate;
      r.shadowMap.autoUpdate = false;
      this.inv.copy(mill.work.matrixWorld).invert();
      const reach = mill.held ? Math.min(mill.held.solids[0].r, 40) : 4;
      // The film, on the table.
      if (this.time >= this.nextGround || this.nextGround > this.time + 1) {
        this.nextGround = this.time + 0.25;
        for (let j = 0, k = 0; j < GROUND; ++j) for (let i = 0; i < GROUND; ++i, k += 4) this.heights[k] = mill.block.height(((i + 0.5) / GROUND - 0.5) * 2 * HALF, ((j + 0.5) / GROUND - 0.5) * 2 * HALF);
        this.ground.needsUpdate = true;
      }
      const l = this.layer.uniforms, e = this.inv.elements;
      l.prev.value = this.film[0].texture; l.ground.value = this.ground; l.pull.value.set(-9810 * e[8], -9810 * e[9]);
      this.v.copy(tip).applyMatrix4(this.inv); l.tip.value.set(this.v.x, this.v.y);
      l.turn.value = s ? Math.min(40, Math.abs(s.table_rpm) * TAU / 60) : 0; l.flow.value = this.flow; l.dt.value = dt; l.time.value = this.time; l.reach.value = reach;
      this.pass(this.layer, this.film[1]); this.film.reverse();

      // The shade in corners.
      const k = this.dark.uniforms;
      k.depthMap.value = this.picture.depthTexture; const P = camera.projectionMatrix.elements; k.lens.value.set(1 / P[0], 1 / P[5], P[10], P[14]); k.size.value.set(this.shade[0].width, this.shade[0].height); k.zoom.value = camera.projectionMatrix.elements[5] / 2;
      this.pass(this.dark, this.shade[0]); this.even.uniforms.map.value = this.shade[0].texture; this.pass(this.even, this.shade[1]);

      // Drops and jets.
      const some = wet ? this.gather() : 0;
      for (const m of [this.front, this.sum]) {
        const c = m.uniforms;
        c.view.value.copy(camera.matrixWorldInverse); c.proj.value.copy(camera.projectionMatrix); c.depthMap.value = this.picture.depthTexture; c.size.value.set(w, h); c.near.value = camera.near; c.far.value = camera.far;
      }
      r.setClearColor(0, 0);
      for (const [m, to] of [[this.front, this.fluid[0]], [this.sum, this.thick]]) { r.setRenderTarget(to); r.clear(); if (some) { this.capsules.m.material = m; r.autoClear = false; r.render(this.capsules.s, camera); r.autoClear = auto; } }
      if (some) for (let k = 0; k < 2; ++k) for (const dir of [[1, 0], [0, 1]]) {
        const c = this.smooth.uniforms;
        c.map.value = this.fluid[0].texture; c.dir.value = dir; c.reach.value = 1.5 * h / (2 * Math.tan(camera.fov * Math.PI / 360));
        this.pass(this.smooth, this.fluid[1]); [this.fluid[0], this.fluid[1]] = [this.fluid[1], this.fluid[0]];
      }

      // All together.
      u.on.value = wet ? 1 : 0; u.shade.value = this.shade[1].texture;
      u.color.value = this.picture.texture; u.depthMap.value = this.picture.depthTexture; u.fluid.value = this.fluid[0].texture; u.thickness.value = this.thick.texture; u.film.value = this.film[0].texture; u.ground.value = this.ground;
      u.view.value.copy(camera.matrixWorldInverse); u.proj.value.copy(camera.projectionMatrix); u.invProj.value.copy(camera.projectionMatrixInverse); u.invView.value.copy(camera.matrixWorld); u.invWork.value.copy(this.inv);
      u.eye.value.setFromMatrixPosition(camera.matrixWorld); u.sun.value.copy(this.sun.position).sub(this.sun.target.position).normalize(); u.tip.value.copy(tip);
      const y0 = mill.bedAt(0, 0), y1 = mill.bedAt(0, -100);
      u.fall.value.set(y0, (y0 - y1) / 100, mill.bed.side + 4); u.slide.value.set(mill.bed.side, mill.bed.tilt); u.bed.value.set(mill.bed.wall, mill.bed.edge, mill.bed.ledge, mill.bed.slope); u.tray.value.set(124, -308, -190, mill.trayAt + 3 + 12 * this.level); u.tank.value.set(436, 730, 1295, this.tankMesh ? this.tankMesh.position.z + 30 : -1e4);
      u.size.value.set(W, H); u.time.value = this.time; u.flow.value = this.flow; u.chute.value = this.chute; u.reach.value = reach; u.base.value = mill.gaugeNow;
      this.pass(final, null);
      r.shadowMap.autoUpdate = shadows;
    }
  }
  return { Water };
})();
