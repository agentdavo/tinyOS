// SPDX-License-Identifier: MIT OR Apache-2.0
// Colours and surfaces of the browser machine. The parts come from CAD and have no
// texture coordinates, so their surfaces are worked out in the shader from the place on
// the part, in millimetres: the grain of powder coat, the lines a grinder leaves, the
// passes of a face mill, brushed stainless, cast aluminium. What is finer than a pixel
// fades out instead of flickering.
"use strict";

const SimSurface = (() => {
  /** A colour as it looks on a screen, for the renderer, which counts in linear light. */
  const tint = (hex) => new THREE.Color(hex).convertSRGBToLinear();

  const COMMON = `
varying vec3 vSurf, vSurfN;
float sHash(vec2 p) { p = fract(p * vec2(123.34, 345.45)); p += dot(p, p + 34.345); return fract(p.x * p.y); }
float sNoise(vec2 p) { vec2 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f); return mix(mix(sHash(i), sHash(i + vec2(1, 0)), f.x), mix(sHash(i + vec2(0, 1)), sHash(i + vec2(1, 1)), f.x), f.y); }
// Tilts a normal by a height in mm.
vec3 sBump(vec3 n, vec3 eye, float h) {
  vec3 x = dFdx(eye), y = dFdy(eye), a = cross(y, n), b = cross(n, x); float d = dot(x, a);
  vec3 m = abs(d) * n - sign(d) * (dFdx(h) * a + dFdy(h) * b); float l = length(m);
  return l > 1e-12 ? m / l : n;                                    // seen edge-on there is no slope to work out
}
`;
  // q: place on the face in mm; px: how many mm a pixel covers. They set h (height, mm),
  // tone (brightness) and rough (added roughness).
  const KINDS = {
    paint: `h = 0.028 * (sNoise(q * 0.9) + 0.5 * sNoise(q * 2.1)) * fine(1.1); tone = 0.965 + 0.05 * sNoise(q * 0.011) + 0.02 * sNoise(q * 0.09); rough = 0.10 * (sNoise(q * 0.02) - 0.5);`,
    ground: `float l = sNoise(vec2(q.x * 0.03, q.y * 3.1)) + 0.6 * sNoise(vec2(q.x * 0.05 + 7.0, q.y * 7.3)); h = 0.0035 * l * fine(0.32); tone = 0.95 + 0.06 * mix(0.8, l, fine(0.32)); rough = 0.10 * (l - 0.8) * fine(0.32) + 0.05 * (sNoise(q * 0.03) - 0.5);`,
    milled: `float lane = floor(q.y / 38.0), off = (fract(q.y / 38.0) - 0.5) * 38.0, l = 0.5 + 0.5 * sin((q.x + sqrt(484.0 - off * off)) * 5.2); h = 0.004 * l * fine(1.2); tone = 0.94 + 0.05 * sHash(vec2(lane, 1.0)) + 0.04 * (l - 0.5) * fine(1.2); rough = 0.08 * (l - 0.5) * fine(1.2) `,
    brushed: `float l = 0.6 * sNoise(vec2(q.x * 0.012, q.y * 1.7)) + 0.4 * sNoise(vec2(q.x * 0.02 + 5.0, q.y * 4.6)); h = 0.006 * l * fine(0.6); tone = 0.90 + 0.16 * mix(0.5, l, fine(0.6)); rough = 0.16 * (l - 0.5) * fine(0.6);`,
    cast: `h = 0.05 * (sNoise(q * 0.7) + 0.6 * sNoise(q * 1.7)) * fine(1.4); tone = 0.90 + 0.14 * sNoise(q * 0.05); rough = 0.12 * (sNoise(q * 0.4) - 0.5) * fine(2.5);`,
    rubber: `h = 0.02 * sNoise(q * 1.5) * fine(0.7); tone = 0.85 + 0.25 * sNoise(q * 0.02); rough = 0.08 * (sNoise(q * 0.05) - 0.5);`,
    concrete: `h = 0.10 * sNoise(q * 0.25) * fine(4.0); tone = 0.86 + 0.16 * sNoise(q * 0.0016) + 0.06 * sNoise(q * 0.012); rough = 0.30 * (sNoise(q * 0.0021 + 9.0) - 0.62);`,
  };

  /** Gives `material` the surface `kind`; returns it. `bare`: up to two heights in mm where
   *  a painted part has a seat milled after painting, so level faces there are bright metal. */
  function finish(material, kind, bare = null) {
    const what = KINDS[kind];
    if (!what) throw new Error(`no surface ${kind}`);
    material.onBeforeCompile = (s) => {
      s.vertexShader = "varying vec3 vSurf, vSurfN;\n" + s.vertexShader.replace("#include <begin_vertex>", "#include <begin_vertex>\n vSurf = position; vSurfN = normal;");
      if (bare) s.uniforms.bare = { value: new THREE.Vector2(bare[0], bare[1] === undefined ? bare[0] : bare[1]) };
      s.fragmentShader = COMMON + (bare ? "uniform vec2 bare;\n" : "") + s.fragmentShader
        .replace("#include <roughnessmap_fragment>", `#include <roughnessmap_fragment>
 float h = 0.0, tone = 1.0, rough = 0.0;
 {
  vec3 w = abs(vSurfN); vec2 q = w.z > w.x && w.z > w.y ? vSurf.yx : w.x > w.y ? vSurf.yz : vSurf.xz;
  float px = max(length(dFdx(vSurf)), length(dFdy(vSurf)));
  #define fine(size) (1.0 - smoothstep(0.25 * (size), 0.9 * (size), px))
  ${what}
 }
 diffuseColor.rgb *= tone; roughnessFactor = clamp(roughnessFactor + rough, 0.05, 1.0);`)
        .replace("#include <metalnessmap_fragment>", `#include <metalnessmap_fragment>
${bare ? " if (vSurfN.z > 0.9 && min(abs(vSurf.z - bare.x), abs(vSurf.z - bare.y)) < 0.3) { metalnessFactor = 0.85; roughnessFactor = 0.36; diffuseColor.rgb = vec3(0.60, 0.62, 0.63) * tone; }" : ""}`)
        .replace("#include <normal_fragment_maps>", "#include <normal_fragment_maps>\n normal = sBump(normal, -vViewPosition, h);");
    };
    material.customProgramCacheKey = () => `surface ${kind} ${!!bare}`;
    return material;
  }
  /** Where faces of two parts lie in the same plane, always the same one is seen: the later in
   *  this list of materials. Without it they flicker as the camera moves. */
  function layers(materials) {
    materials.forEach((m, i) => { m.polygonOffset = true; m.polygonOffsetFactor = -0.15 * i; m.polygonOffsetUnits = -3 * i; });
  }
  return { tint, finish, layers, KINDS: Object.keys(KINDS) };
})();
if (typeof module !== "undefined") module.exports = SimSurface;
