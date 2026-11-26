/* Self-contained WebGL 2.0 3D Mountain-Coast-Industrial Environment & Shrouded Quadrotor Engine
 * Zero external libraries — runs 100% offline on GPU via WebGL2 (#version 300 es).
 */
(function () {
  "use strict";

  // ---------- Deterministic Procedural Terrain & Road Math ----------
  function fract(x) { return x - Math.floor(x); }
  function lerp(a, b, t) { return a + (b - a) * t; }
  function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }
  function smoothstep(e0, e1, x) {
    const t = clamp((x - e0) / (e1 - e0 || 1e-6), 0, 1);
    return t * t * (3 - 2 * t);
  }

  function hash2(ix, iy) {
    return fract(Math.sin(ix * 127.1 + iy * 311.7) * 43758.5453123);
  }

  function vnoise(x, y) {
    const ix = Math.floor(x), iy = Math.floor(y);
    const fx = x - ix, fy = y - iy;
    const ux = fx * fx * (3 - 2 * fx), uy = fy * fy * (3 - 2 * fy);
    const a = hash2(ix, iy), b = hash2(ix + 1, iy);
    const c = hash2(ix, iy + 1), d = hash2(ix + 1, iy + 1);
    return lerp(lerp(a, b, ux), lerp(c, d, ux), uy);
  }

  function fbm(x, y, octaves) {
    let v = 0, amp = 0.5, freq = 1.0;
    for (let i = 0; i < octaves; i++) {
      v += amp * vnoise(x * freq, y * freq);
      freq *= 2.03;
      amp *= 0.5;
    }
    return v;
  }

  function ridgedFbm(x, y, octaves) {
    let v = 0, amp = 0.55, freq = 1.0;
    for (let i = 0; i < octaves; i++) {
      const n = 1.0 - Math.abs(vnoise(x * freq, y * freq) * 2.0 - 1.0);
      v += amp * n * n;
      freq *= 2.07;
      amp *= 0.48;
    }
    return v;
  }

  // Winding mountain access road polyline from SW foothills into West gate (-52, -18)
  const ROAD_PTS = [
    [-280, -175], [-225, -155], [-175, -122], [-135, -80],
    [-108, -42], [-80, -24], [-50, -18], [-15, -12], [0, 0]
  ];

  function roadDistance(x, y) {
    let best = 1e9;
    for (let i = 0; i < ROAD_PTS.length - 1; i++) {
      const ax = ROAD_PTS[i][0], ay = ROAD_PTS[i][1];
      const bx = ROAD_PTS[i + 1][0], by = ROAD_PTS[i + 1][1];
      const vx = bx - ax, vy = by - ay;
      const len2 = vx * vx + vy * vy || 1;
      const t = clamp(((x - ax) * vx + (y - ay) * vy) / len2, 0, 1);
      const d = Math.hypot(x - (ax + t * vx), y - (ay + t * vy));
      if (d < best) best = d;
    }
    return best;
  }

  const WATER_LEVEL = -1.2;

  function terrainHeight(x, y) {
    // 1. Central Industrial Plateau flattened smoothly to z=0 inside [-56, 56]
    const boxD = Math.max(Math.abs(x), Math.abs(y));
    const padBlend = smoothstep(52.0, 88.0, boxD);

    // 2. Southeast / South alpine coastal bay basin (right side of flight path!)
    const bayCoord = (x * 0.72 - y * 0.69) - 48.0 + 18.0 * Math.sin(x * 0.025 + y * 0.02);
    const bayMask = smoothstep(-10.0, 48.0, bayCoord) * smoothstep(54.0, 82.0, boxD);

    // 3. Surrounding rugged alpine mountains (NW, N, NE, W, SW)
    const r = Math.hypot(x, y);
    const ringRise = smoothstep(68.0, 255.0, r);
    const peaks = ridgedFbm(x * 0.011 + 3.1, y * 0.011 - 1.7, 5);
    const detail = fbm(x * 0.035, y * 0.035, 3) - 0.5;
    let h = (peaks * 78.0 * ringRise + detail * 6.5 + smoothstep(140.0, 290.0, r) * 26.0) * padBlend;

    // Carve bay basin below WATER_LEVEL
    h = lerp(h, -7.5 + detail * 1.8, bayMask);

    // Gently grade road bed so road looks carved into the hillside
    const rd = roadDistance(x, y);
    if (rd < 11.0 && bayMask < 0.35) {
      const roadBase = Math.max(0.0, h * 0.52 + 1.2 * smoothstep(55.0, 140.0, boxD));
      h = lerp(roadBase, h, smoothstep(4.2, 11.0, rd));
    }
    return h;
  }

  // ---------- 4x4 Column-Major Matrix Helpers ----------
  function mat4Identity() {
    const m = new Float32Array(16);
    m[0] = m[5] = m[10] = m[15] = 1;
    return m;
  }

  function mat4Multiply(a, b) {
    const out = new Float32Array(16);
    for (let c = 0; c < 4; c++) {
      for (let r = 0; r < 4; r++) {
        out[c * 4 + r] =
          a[0 * 4 + r] * b[c * 4 + 0] +
          a[1 * 4 + r] * b[c * 4 + 1] +
          a[2 * 4 + r] * b[c * 4 + 2] +
          a[3 * 4 + r] * b[c * 4 + 3];
      }
    }
    return out;
  }

  function mat4Perspective(fovRad, aspect, near, far) {
    const f = 1.0 / Math.tan(fovRad * 0.5);
    const nf = 1.0 / (near - far);
    const m = new Float32Array(16);
    m[0] = f / aspect;
    m[5] = f;
    m[10] = (far + near) * nf;
    m[11] = -1;
    m[14] = 2 * far * near * nf;
    return m;
  }

  function mat4LookAt(eye, center, up) {
    let zx = eye.x - center.x, zy = eye.y - center.y, zz = eye.z - center.z;
    let zl = Math.hypot(zx, zy, zz) || 1;
    zx /= zl; zy /= zl; zz /= zl;

    let xx = up.y * zz - up.z * zy;
    let xy = up.z * zx - up.x * zz;
    let xz = up.x * zy - up.y * zx;
    let xl = Math.hypot(xx, xy, xz);
    if (xl < 1e-5) { xx = 1; xy = 0; xz = 0; xl = 1; }
    xx /= xl; xy /= xl; xz /= xl;

    const yx = zy * xz - zz * xy;
    const yy = zz * xx - zx * xz;
    const yz = zx * xy - zy * xx;

    const m = new Float32Array(16);
    m[0] = xx; m[1] = yx; m[2] = zx; m[3] = 0;
    m[4] = xy; m[5] = yy; m[6] = zy; m[7] = 0;
    m[8] = xz; m[9] = yz; m[10] = zz; m[11] = 0;
    m[12] = -(xx * eye.x + xy * eye.y + xz * eye.z);
    m[13] = -(yx * eye.x + yy * eye.y + yz * eye.z);
    m[14] = -(zx * eye.x + zy * eye.y + zz * eye.z);
    m[15] = 1;
    return m;
  }

  function mat4Translate(x, y, z) {
    const m = mat4Identity();
    m[12] = x; m[13] = y; m[14] = z;
    return m;
  }

  function mat4Scale(sx, sy, sz) {
    const m = mat4Identity();
    m[0] = sx; m[5] = sy; m[10] = sz;
    return m;
  }

  function mat4RotateZ(a) {
    const m = mat4Identity(), c = Math.cos(a), s = Math.sin(a);
    m[0] = c; m[1] = s; m[4] = -s; m[5] = c;
    return m;
  }

  function mat4RotateY(a) {
    const m = mat4Identity(), c = Math.cos(a), s = Math.sin(a);
    m[0] = c; m[2] = -s; m[8] = s; m[10] = c;
    return m;
  }

  function mat4RotateX(a) {
    const m = mat4Identity(), c = Math.cos(a), s = Math.sin(a);
    m[5] = c; m[6] = s; m[9] = -s; m[10] = c;
    return m;
  }

  // ---------- Geometry Builder Helper (11 floats/vertex: pos3, norm3, col4, matId1) ----------
  class MeshBuilder {
    constructor() { this.data = []; }

    pushVert(px, py, pz, nx, ny, nz, r, g, b, a, matId) {
      this.data.push(px, py, pz, nx, ny, nz, r, g, b, a, matId);
    }

    addTri(p1, p2, p3, col, matId = 0.0, customNormals = null) {
      let n1, n2, n3;
      if (customNormals) {
        [n1, n2, n3] = customNormals;
      } else {
        const ux = p2[0] - p1[0], uy = p2[1] - p1[1], uz = p2[2] - p1[2];
        const vx = p3[0] - p1[0], vy = p3[1] - p1[1], vz = p3[2] - p1[2];
        let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        const nl = Math.hypot(nx, ny, nz) || 1;
        n1 = n2 = n3 = [nx / nl, ny / nl, nz / nl];
      }
      this.pushVert(p1[0], p1[1], p1[2], n1[0], n1[1], n1[2], col[0], col[1], col[2], col[3], matId);
      this.pushVert(p2[0], p2[1], p2[2], n2[0], n2[1], n2[2], col[0], col[1], col[2], col[3], matId);
      this.pushVert(p3[0], p3[1], p3[2], n3[0], n3[1], n3[2], col[0], col[1], col[2], col[3], matId);
    }

    addQuad(p1, p2, p3, p4, col, matId = 0.0) {
      this.addTri(p1, p2, p3, col, matId);
      this.addTri(p1, p3, p4, col, matId);
    }

    addBox(x0, x1, y0, y1, z0, z1, col, matId = 0.0, includeBottom = false) {
      // Top (+Z)
      this.addQuad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1], col, matId);
      if (includeBottom) {
        this.addQuad([x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [x0, y0, z0], col, matId);
      }
      // Front (-Y), Back (+Y), Right (+X), Left (-X)
      this.addQuad([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1], col, matId);
      this.addQuad([x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1], col, matId);
      this.addQuad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1], col, matId);
      this.addQuad([x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1], col, matId);
    }

    addCylinder(cx, cy, z0, z1, rBot, rTop, segs, col, matId = 0.0, capTop = true) {
      for (let i = 0; i < segs; i++) {
        const a0 = (i / segs) * Math.PI * 2;
        const a1 = ((i + 1) / segs) * Math.PI * 2;
        const c0 = Math.cos(a0), s0 = Math.sin(a0);
        const c1 = Math.cos(a1), s1 = Math.sin(a1);
        const p1 = [cx + c0 * rBot, cy + s0 * rBot, z0];
        const p2 = [cx + c1 * rBot, cy + s1 * rBot, z0];
        const p3 = [cx + c1 * rTop, cy + s1 * rTop, z1];
        const p4 = [cx + c0 * rTop, cy + s0 * rTop, z1];
        this.addTri(p1, p2, p3, col, matId, [[c0, s0, 0.2], [c1, s1, 0.2], [c1, s1, 0.2]]);
        this.addTri(p1, p3, p4, col, matId, [[c0, s0, 0.2], [c1, s1, 0.2], [c0, s0, 0.2]]);
        if (capTop && rTop > 0.001) {
          this.addTri([cx, cy, z1], p4, p3, col, matId, [[0, 0, 1], [0, 0, 1], [0, 0, 1]]);
        }
      }
    }

    addRingDuct(cx, cy, z0, z1, rInner, rOuter, segs, colOuter, colInner, colTop) {
      for (let i = 0; i < segs; i++) {
        const a0 = (i / segs) * Math.PI * 2;
        const a1 = ((i + 1) / segs) * Math.PI * 2;
        const c0 = Math.cos(a0), s0 = Math.sin(a0);
        const c1 = Math.cos(a1), s1 = Math.sin(a1);
        // Outer wall
        this.addQuad(
          [cx + c0 * rOuter, cy + s0 * rOuter, z0],
          [cx + c1 * rOuter, cy + s1 * rOuter, z0],
          [cx + c1 * rOuter, cy + s1 * rOuter, z1],
          [cx + c0 * rOuter, cy + s0 * rOuter, z1],
          colOuter, 0.0
        );
        // Inner wall
        this.addQuad(
          [cx + c1 * rInner, cy + s1 * rInner, z0],
          [cx + c0 * rInner, cy + s0 * rInner, z0],
          [cx + c0 * rInner, cy + s0 * rInner, z1],
          [cx + c1 * rInner, cy + s1 * rInner, z1],
          colInner, 0.0
        );
        // Top rim
        this.addQuad(
          [cx + c0 * rInner, cy + s0 * rInner, z1],
          [cx + c0 * rOuter, cy + s0 * rOuter, z1],
          [cx + c1 * rOuter, cy + s1 * rOuter, z1],
          [cx + c1 * rInner, cy + s1 * rInner, z1],
          colTop, 0.0
        );
        // Bottom rim
        this.addQuad(
          [cx + c1 * rInner, cy + s1 * rInner, z0],
          [cx + c1 * rOuter, cy + s1 * rOuter, z0],
          [cx + c0 * rOuter, cy + s0 * rOuter, z0],
          [cx + c0 * rInner, cy + s0 * rInner, z0],
          colTop, 0.0
        );
      }
    }

    toFloat32() { return new Float32Array(this.data); }
    get vertexCount() { return this.data.length / 11; }
  }

  // ---------- GLSL Shaders (WebGL 2.0) ----------
  const SKY_VS = `#version 300 es
  precision highp float;
  const vec2 verts[3] = vec2[3](vec2(-1.0, -1.0), vec2(3.0, -1.0), vec2(-1.0, 3.0));
  out vec2 vUV;
  void main() {
    vUV = verts[gl_VertexID];
    gl_Position = vec4(verts[gl_VertexID], 0.9999, 1.0);
  }`;

  const SKY_FS = `#version 300 es
  precision highp float;
  in vec2 vUV;
  uniform vec3 uCamFwd;
  uniform vec3 uCamRight;
  uniform vec3 uCamUp;
  uniform float uAspect;
  uniform vec3 uSunDir;
  out vec4 fragColor;
  void main() {
    float fovScale = tan(0.46);
    vec3 dir = normalize(uCamFwd + vUV.x * uAspect * fovScale * uCamRight + vUV.y * fovScale * uCamUp);
    float z = clamp(dir.z, -0.2, 1.0);
    vec3 zenith = vec3(0.24, 0.44, 0.68);
    vec3 horizon = vec3(0.70, 0.79, 0.88);
    vec3 groundFog = vec3(0.56, 0.65, 0.75);
    vec3 col = z >= 0.0 ? mix(horizon, zenith, pow(z, 0.55)) : mix(horizon, groundFog, clamp(-z * 4.0, 0.0, 1.0));
    float sunDot = max(dot(dir, normalize(uSunDir)), 0.0);
    col += vec3(1.0, 0.94, 0.82) * (pow(sunDot, 280.0) * 1.4 + pow(sunDot, 12.0) * 0.22);
    fragColor = vec4(col, 1.0);
  }`;

  const WORLD_VS = `#version 300 es
  precision highp float;
  layout(location = 0) in vec3 aPos;
  layout(location = 1) in vec3 aNormal;
  layout(location = 2) in vec4 aColor;
  layout(location = 3) in float aMatId;

  uniform mat4 uViewProj;
  uniform mat4 uModel;

  out vec3 vWorldPos;
  out vec3 vNormal;
  out vec4 vColor;
  out float vMatId;

  void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vNormal = normalize(mat3(uModel) * aNormal);
    vColor = aColor;
    vMatId = aMatId;
    gl_Position = uViewProj * wp;
  }`;

  const WORLD_FS = `#version 300 es
  precision highp float;
  in vec3 vWorldPos;
  in vec3 vNormal;
  in vec4 vColor;
  in float vMatId;

  uniform vec3 uEyePos;
  uniform vec3 uSunDir;
  uniform float uTime;
  uniform float uGlobalAlpha;

  out vec4 fragColor;

  float hash(vec2 p) {
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
  }
  float noise(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1.0, 0.0)), u.x),
               mix(hash(i + vec2(0.0, 1.0)), hash(i + vec2(1.0, 1.0)), u.x), u.y);
  }
  float fbm(vec2 p) {
    float v = 0.0, a = 0.5;
    for (int i = 0; i < 4; i++) { v += a * noise(p); p *= 2.05; a *= 0.5; }
    return v;
  }

  void main() {
    vec3 sun = normalize(uSunDir);
    vec3 V = normalize(uEyePos - vWorldPos);
    float dist = length(uEyePos - vWorldPos);
    vec3 fogCol = vec3(0.68, 0.77, 0.86);
    float fogFactor = clamp(1.0 - exp(-pow(dist * 0.0021, 1.65)), 0.0, 0.84);

    // Mat 4: Emissive trails, beacons, HUD markers
    if (vMatId > 3.5) {
      vec3 c = mix(vColor.rgb, fogCol, fogFactor * 0.45);
      fragColor = vec4(c, vColor.a * uGlobalAlpha);
      return;
    }

    // Mat 3: Holographic Geofence Walls
    if (vMatId > 2.5) {
      float scan = 0.65 + 0.35 * sin(vWorldPos.z * 1.4 - uTime * 3.0);
      float vFade = clamp(1.0 - vWorldPos.z / 58.0, 0.15, 1.0);
      float gridX = step(0.94, fract(vWorldPos.x * 0.1)) + step(0.94, fract(vWorldPos.y * 0.1));
      float alpha = (vColor.a * scan * vFade + gridX * 0.08) * uGlobalAlpha;
      fragColor = vec4(vColor.rgb * (1.1 + gridX * 0.3), clamp(alpha, 0.02, 0.55));
      return;
    }

    // Mat 2: Animated Specular Coastal / Alpine Water
    if (vMatId > 1.5) {
      float depth = vColor.r; // water depth encoded in vColor.r
      vec2 wp = vWorldPos.xy;
      float w1 = noise(wp * 0.22 + vec2(uTime * 0.55, uTime * 0.32));
      float w2 = noise(wp * 0.58 - vec2(uTime * 0.41, -uTime * 0.48));
      float w3 = noise(wp * 1.35 + vec2(-uTime * 0.8, uTime * 0.6));
      vec3 N = normalize(vec3((w1 - 0.5) * 0.26 + (w2 - 0.5) * 0.18, (w2 - 0.5) * 0.26 + (w3 - 0.5) * 0.16, 1.0));

      float fresnel = pow(1.0 - max(dot(N, V), 0.0), 4.0);
      vec3 deepWater = vec3(0.08, 0.21, 0.34);
      vec3 shallowWater = vec3(0.16, 0.38, 0.48);
      vec3 skyRefl = vec3(0.66, 0.77, 0.88);
      vec3 waterCol = mix(shallowWater, deepWater, clamp(depth / 5.5, 0.0, 1.0));
      waterCol = mix(waterCol, skyRefl, clamp(0.18 + 0.68 * fresnel, 0.0, 0.88));

      // Sun glint ripples
      vec3 H = normalize(sun + V);
      float spec = pow(max(dot(N, H), 0.0), 140.0) * 1.35 + pow(max(dot(N, H), 0.0), 24.0) * 0.22;
      waterCol += vec3(1.0, 0.96, 0.88) * spec;

      // White surf / ice foam along rocky shoreline (smooth per-vertex depth)
      float foamNoise = fbm(wp * 0.35 + vec2(uTime * 0.18, -uTime * 0.12));
      float shoreMask = clamp(1.0 - depth / 2.2, 0.0, 1.0);
      float foam = smoothstep(0.32, 0.72, shoreMask + foamNoise * 0.42 * shoreMask);
      waterCol = mix(waterCol, vec3(0.90, 0.94, 0.97), foam * 0.88);

      waterCol = mix(waterCol, fogCol, fogFactor);
      float edgeAlpha = mix(0.92, 0.96, foam) * smoothstep(0.0, 0.28, depth + foam * 0.18);
      fragColor = vec4(waterCol, edgeAlpha * uGlobalAlpha);
      return;
    }

    // Mat 1: Procedural Micro-Detailed Mountain, Cliff, Snow, Road & Pad Terrain
    if (vMatId > 0.5) {
      vec3 N = normalize(vNormal);
      float detailN = fbm(vWorldPos.xy * 0.28);
      float fineN = noise(vWorldPos.xy * 1.4);
      N = normalize(N + vec3((detailN - 0.5) * 0.22, (fineN - 0.5) * 0.22, 0.0));

      float roadMask = vColor.g;
      float padMask = vColor.b;
      float slope = 1.0 - clamp(N.z, 0.0, 1.0);
      float h = vWorldPos.z;

      vec3 grass = mix(vec3(0.20, 0.29, 0.17), vec3(0.28, 0.35, 0.22), detailN);
      vec3 rock = mix(vec3(0.34, 0.36, 0.39), vec3(0.50, 0.53, 0.57), detailN * 0.8 + fineN * 0.2);
      vec3 snow = mix(vec3(0.84, 0.88, 0.93), vec3(0.95, 0.97, 1.0), fineN);

      // Blend grass -> granite rock by slope and altitude
      vec3 base = mix(grass, rock, clamp(slope * 2.6 + smoothstep(14.0, 34.0, h) * 0.65, 0.0, 1.0));
      // Snow in upper gullies and high ridges (matching alpine screenshot!)
      float snowMask = smoothstep(22.0, 52.0, h + detailN * 14.0) * smoothstep(0.62, 0.22, slope);
      base = mix(base, snow, snowMask);

      // Wet shoreline rock band near WATER_LEVEL (-1.2)
      float shoreBand = smoothstep(1.6, -0.4, abs(h - (-1.0)));
      base = mix(base, vec3(0.25, 0.28, 0.31), shoreBand * (1.0 - padMask));

      // Industrial concrete compound pad
      if (padMask > 0.02) {
        float grid = step(0.96, fract(vWorldPos.x * 0.125)) + step(0.96, fract(vWorldPos.y * 0.125));
        vec3 concrete = vec3(0.30, 0.33, 0.37) + fineN * 0.04 - grid * 0.035;
        base = mix(base, concrete, padMask);
      }

      // Winding mountain asphalt road
      if (roadMask > 0.02) {
        vec3 asphalt = vec3(0.22, 0.23, 0.25) + (fineN - 0.5) * 0.04;
        base = mix(base, asphalt, roadMask);
      }

      float diff = max(dot(N, sun), 0.0);
      vec3 skyAmb = mix(vec3(0.26, 0.30, 0.36), vec3(0.42, 0.49, 0.58), N.z * 0.5 + 0.5);
      vec3 lit = base * (skyAmb + vec3(1.0, 0.95, 0.86) * diff * 0.88);
      lit = mix(lit, fogCol, fogFactor);
      fragColor = vec4(lit, 1.0);
      return;
    }

    // Mat 0: Standard Lit 3D Objects (Shrouded Drone, Buildings, Pine Trees, Radar)
    vec3 N = normalize(vNormal);
    if (!gl_FrontFacing) N = -N;
    float diff = max(dot(N, sun), 0.0);
    vec3 H = normalize(sun + V);
    float spec = pow(max(dot(N, H), 0.0), 42.0) * 0.35;
    float rim = pow(1.0 - max(dot(N, V), 0.0), 3.0) * 0.14;
    vec3 amb = mix(vec3(0.25, 0.29, 0.36), vec3(0.44, 0.50, 0.60), N.z * 0.5 + 0.5);
    vec3 lit = vColor.rgb * (amb + vec3(1.0, 0.96, 0.88) * diff * 0.85) + vec3(spec + rim);
    lit = mix(lit, fogCol, fogFactor * 0.85);
    fragColor = vec4(lit, vColor.a * uGlobalAlpha);
  }`;

  // ---------- Main WebGL 2.0 Viewport Class ----------
  class Viewport3D {
    constructor(canvas, onAddWaypoint, onCameraModeChange = null) {
      this.canvas = canvas;
      this.onAddWaypoint = onAddWaypoint;
      this.onCameraModeChange = onCameraModeChange;
      this.gl = canvas.getContext("webgl2", { antialias: true, alpha: false });
      this.cameraMode = "chase"; // chase | free | orbit | fpv | top
      this.showGeofence = true;
      this.showGhost = true;
      this.wpPlaceMode = false;

      // Orbit / Free camera parameters
      this.yaw = 0.62;
      this.pitch = 0.34;
      this.dist = 165.0;
      this.chaseDist = 11.5;
      this.target = { x: -35, y: -25, z: 14 };
      this.freeEye = { x: -145, y: -108, z: 34 };
      this.freeYaw = 0.62;
      this.freePitch = -0.18;

      // Smooth chase camera & 60 FPS interpolated drone pose
      this._chaseEye = null;
      this._chaseLook = null;
      this._chasePitchOffset = 0.0;
      this._smoothRef = null;
      this._smoothRep = null;
      this._smoothAtt = null;
      this.mouseSteerEnabled = false;
      this._pendingMouseDeltaX = 0.0;
      this._lastTrailKey = "";
      this._lastWpKey = "";

      this.dragging = false;
      this.panning = false;
      this.lastX = 0;
      this.lastY = 0;
      this.camKeys = new Set();
      this.state = null;
      this._builtSiteKey = "";
      this._propAngles = [0, 0.8, 1.6, 2.4];
      this._lastFrameMs = performance.now();

      if (this.gl) {
        this._initGL();
      }
      this._bindEvents();
      this._startRenderLoop();
    }

    _compile(type, src) {
      const gl = this.gl;
      const sh = gl.createShader(type);
      gl.shaderSource(sh, src);
      gl.compileShader(sh);
      if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
        console.error("Shader error:", gl.getShaderInfoLog(sh));
      }
      return sh;
    }

    _link(vsSrc, fsSrc) {
      const gl = this.gl;
      const prog = gl.createProgram();
      gl.attachShader(prog, this._compile(gl.VERTEX_SHADER, vsSrc));
      gl.attachShader(prog, this._compile(gl.FRAGMENT_SHADER, fsSrc));
      gl.linkProgram(prog);
      if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
        console.error("Program link error:", gl.getProgramInfoLog(prog));
      }
      return prog;
    }

    _uploadMesh(builder, usage = null) {
      const gl = this.gl;
      const vao = gl.createVertexArray();
      const vbo = gl.createBuffer();
      gl.bindVertexArray(vao);
      gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
      const arr = builder instanceof Float32Array ? builder : builder.toFloat32();
      gl.bufferData(gl.ARRAY_BUFFER, arr, usage || gl.STATIC_DRAW);
      const stride = 11 * 4;
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, stride, 0);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 3, gl.FLOAT, false, stride, 12);
      gl.enableVertexAttribArray(2);
      gl.vertexAttribPointer(2, 4, gl.FLOAT, false, stride, 24);
      gl.enableVertexAttribArray(3);
      gl.vertexAttribPointer(3, 1, gl.FLOAT, false, stride, 40);
      gl.bindVertexArray(null);
      return { vao, vbo, count: arr.length / 11 };
    }

    _initGL() {
      const gl = this.gl;
      this.skyProg = this._link(SKY_VS, SKY_FS);
      this.skyVao = gl.createVertexArray();
      this.skyLocs = {
        uCamFwd: gl.getUniformLocation(this.skyProg, "uCamFwd"),
        uCamRight: gl.getUniformLocation(this.skyProg, "uCamRight"),
        uCamUp: gl.getUniformLocation(this.skyProg, "uCamUp"),
        uAspect: gl.getUniformLocation(this.skyProg, "uAspect"),
        uSunDir: gl.getUniformLocation(this.skyProg, "uSunDir"),
      };

      this.worldProg = this._link(WORLD_VS, WORLD_FS);
      this.worldLocs = {
        uViewProj: gl.getUniformLocation(this.worldProg, "uViewProj"),
        uModel: gl.getUniformLocation(this.worldProg, "uModel"),
        uEyePos: gl.getUniformLocation(this.worldProg, "uEyePos"),
        uSunDir: gl.getUniformLocation(this.worldProg, "uSunDir"),
        uTime: gl.getUniformLocation(this.worldProg, "uTime"),
        uGlobalAlpha: gl.getUniformLocation(this.worldProg, "uGlobalAlpha"),
      };

      this._buildTerrainAndWater();
      this._buildPineForest();
      this._buildShroudedDrone();
      this.dynTrail = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
      this.dynWaypoints = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
    }

    _buildTerrainAndWater() {
      const N = 160;
      const half = 300.0;
      const step = (2 * half) / N;
      const hGrid = new Float32Array((N + 1) * (N + 1));
      for (let j = 0; j <= N; j++) {
        const y = -half + j * step;
        for (let i = 0; i <= N; i++) {
          const x = -half + i * step;
          hGrid[j * (N + 1) + i] = terrainHeight(x, y);
        }
      }

      const normAt = (i, j) => {
        const il = Math.max(0, i - 1), ir = Math.min(N, i + 1);
        const jd = Math.max(0, j - 1), ju = Math.min(N, j + 1);
        const dzdx = (hGrid[j * (N + 1) + ir] - hGrid[j * (N + 1) + il]) / ((ir - il) * step || 1);
        const dzdy = (hGrid[ju * (N + 1) + i] - hGrid[jd * (N + 1) + i]) / ((ju - jd) * step || 1);
        const nx = -dzdx, ny = -dzdy, nz = 1.0;
        const nl = Math.hypot(nx, ny, nz) || 1;
        return [nx / nl, ny / nl, nz / nl];
      };

      const tMesh = new MeshBuilder();
      const wMesh = new MeshBuilder();

      for (let j = 0; j < N; j++) {
        const y0 = -half + j * step, y1 = y0 + step;
        for (let i = 0; i < N; i++) {
          const x0 = -half + i * step, x1 = x0 + step;
          const z00 = hGrid[j * (N + 1) + i];
          const z10 = hGrid[j * (N + 1) + (i + 1)];
          const z11 = hGrid[(j + 1) * (N + 1) + (i + 1)];
          const z01 = hGrid[(j + 1) * (N + 1) + i];

          const n00 = normAt(i, j), n10 = normAt(i + 1, j);
          const n11 = normAt(i + 1, j + 1), n01 = normAt(i, j + 1);

          const cx = (x0 + x1) * 0.5, cy = (y0 + y1) * 0.5;
          const rMask = 1.0 - smoothstep(3.2, 5.2, roadDistance(cx, cy));
          const pMask = 1.0 - smoothstep(49.0, 56.0, Math.max(Math.abs(cx), Math.abs(cy)));
          const col = [0.0, rMask, pMask, 1.0];

          tMesh.addTri([x0, y0, z00], [x1, y0, z10], [x1, y1, z11], col, 1.0, [n00, n10, n11]);
          tMesh.addTri([x0, y0, z00], [x1, y1, z11], [x0, y1, z01], col, 1.0, [n00, n11, n01]);

          // Water quad with smooth per-vertex depth for seamless shoreline foam
          const minZ = Math.min(z00, z10, z11, z01);
          if (minZ < WATER_LEVEL + 0.35) {
            const d00 = Math.max(0.0, WATER_LEVEL - z00);
            const d10 = Math.max(0.0, WATER_LEVEL - z10);
            const d11 = Math.max(0.0, WATER_LEVEL - z11);
            const d01 = Math.max(0.0, WATER_LEVEL - z01);
            wMesh.pushVert(x0, y0, WATER_LEVEL, 0, 0, 1, d00, 0, 0, 0.92, 2.0);
            wMesh.pushVert(x1, y0, WATER_LEVEL, 0, 0, 1, d10, 0, 0, 0.92, 2.0);
            wMesh.pushVert(x1, y1, WATER_LEVEL, 0, 0, 1, d11, 0, 0, 0.92, 2.0);
            wMesh.pushVert(x0, y0, WATER_LEVEL, 0, 0, 1, d00, 0, 0, 0.92, 2.0);
            wMesh.pushVert(x1, y1, WATER_LEVEL, 0, 0, 1, d11, 0, 0, 0.92, 2.0);
            wMesh.pushVert(x0, y1, WATER_LEVEL, 0, 0, 1, d01, 0, 0, 0.92, 2.0);
          }
        }
      }
      this.terrainMesh = this._uploadMesh(tMesh);
      this.waterMesh = this._uploadMesh(wMesh);
    }

    _buildPineForest() {
      const trees = new MeshBuilder();
      for (let k = 0; k < 560; k++) {
        const rx = (hash2(k * 1.7, 9.3) * 2 - 1) * 275;
        const ry = (hash2(k * 3.1, 21.7) * 2 - 1) * 275;
        if (Math.max(Math.abs(rx), Math.abs(ry)) < 60) continue; // Keep industrial pad clear
        if (roadDistance(rx, ry) < 9.5) continue; // Keep mountain road clear
        const hz = terrainHeight(rx, ry);
        if (hz < WATER_LEVEL + 1.4 || hz > 54.0) continue;
        // Check local slope
        const sx = terrainHeight(rx + 2, ry) - hz;
        const sy = terrainHeight(rx, ry + 2) - hz;
        if (Math.hypot(sx, sy) > 1.75) continue;

        const scale = 0.85 + hash2(k, 55.1) * 0.75;
        const hTrunk = 2.2 * scale;
        trees.addCylinder(rx, ry, hz - 0.3, hz + hTrunk, 0.35 * scale, 0.25 * scale, 5, [0.28, 0.20, 0.14, 1], 0.0, false);
        const shade = 0.82 + hash2(k, 88.4) * 0.35;
        const foliage = [0.11 * shade, 0.24 * shade, 0.14 * shade, 1.0];
        trees.addCylinder(rx, ry, hz + hTrunk * 0.7, hz + 5.2 * scale, 2.3 * scale, 0.05, 6, foliage, 0.0, false);
        trees.addCylinder(rx, ry, hz + 3.4 * scale, hz + 7.8 * scale, 1.85 * scale, 0.05, 6, foliage, 0.0, false);
        trees.addCylinder(rx, ry, hz + 5.8 * scale, hz + 10.2 * scale, 1.3 * scale, 0.02, 6, foliage, 0.0, false);
      }
      this.treeMesh = this._uploadMesh(trees);
    }

    _buildShroudedDrone() {
      // Shrouded 4-duct AR.Drone-style quadrotor matching the reference image!
      // Local drone body frame: +X = Forward, +Y = Left, +Z = Up (base scale ~ 1.0m radius)
      const body = new MeshBuilder();
      const ghost = new MeshBuilder();

      const buildInto = (mb, cBody, cCanopy, cOuterDuct, cInnerDuct, cRim, alpha) => {
        // Sleek central fuselage pod
        mb.addCylinder(0, 0, -0.10, 0.14, 0.30, 0.22, 12, [...cBody, alpha], 0.0, true);
        mb.addBox(-0.68, 0.72, -0.22, 0.22, -0.09, 0.11, [...cBody, alpha], 0.0, true);
        mb.addBox(-0.35, 0.58, -0.15, 0.15, 0.11, 0.21, [...cCanopy, alpha], 0.0, true);
        // Glowing purple/cyan rear power core LED
        mb.addBox(-0.71, -0.64, -0.11, 0.11, -0.04, 0.08, [0.78, 0.22, 0.98, alpha], 4.0, true);

        // 4 diagonal X-arms + 4 circular protective rotor shrouds
        const armD = 0.78;
        const hubs = [
          [armD, armD],   // Front-Left
          [armD, -armD],  // Front-Right
          [-armD, -armD], // Rear-Right
          [-armD, armD],  // Rear-Left
        ];
        for (const [hx, hy] of hubs) {
          // Arm strut
          const ang = Math.atan2(hy, hx);
          const wx = -Math.sin(ang) * 0.07, wy = Math.cos(ang) * 0.07;
          mb.addQuad([0 + wx, 0 + wy, 0.03], [hx + wx, hy + wy, 0.03], [hx - wx, hy - wy, 0.03], [0 - wx, 0 - wy, 0.03], [...cBody, alpha], 0.0);
          mb.addQuad([0 - wx, 0 - wy, -0.04], [hx - wx, hy - wy, -0.04], [hx + wx, hy + wy, -0.04], [0 + wx, 0 + wy, -0.04], [...cBody, alpha], 0.0);
          // Motor center hub
          mb.addCylinder(hx, hy, -0.08, 0.10, 0.11, 0.09, 10, [0.65, 0.68, 0.72, alpha], 0.0, true);
          // Circular protective rotor shroud duct
          mb.addRingDuct(hx, hy, -0.11, 0.13, 0.54, 0.63, 22, [...cOuterDuct, alpha], [...cInnerDuct, alpha], [...cRim, alpha]);
        }
      };

      buildInto(
        body,
        [0.14, 0.16, 0.20],
        [0.22, 0.26, 0.33],
        [0.13, 0.15, 0.18],
        [0.24, 0.13, 0.14],
        [0.22, 0.25, 0.30],
        1.0
      );
      buildInto(
        ghost,
        [0.95, 0.28, 0.28],
        [1.0, 0.45, 0.45],
        [0.95, 0.25, 0.25],
        [0.95, 0.35, 0.35],
        [1.0, 0.45, 0.45],
        0.38
      );

      this.droneBodyMesh = this._uploadMesh(body);
      this.droneGhostMesh = this._uploadMesh(ghost);

      // Build White Front Propeller & Red Rear Propeller meshes (opaque blades + translucent blur discs)
      const makePropBlades = (colBlade) => {
        const pm = new MeshBuilder();
        pm.addBox(-0.50, 0.50, -0.065, 0.065, 0.02, 0.045, [...colBlade, 1.0], 0.0, true);
        pm.addBox(-0.065, 0.065, -0.50, 0.50, 0.02, 0.045, [...colBlade, 1.0], 0.0, true);
        return this._uploadMesh(pm);
      };
      const makePropDisc = (colDisc) => {
        const dm = new MeshBuilder();
        dm.addCylinder(0, 0, 0.028, 0.036, 0.0, 0.51, 20, [...colDisc, 0.22], 0.0, true);
        return this._uploadMesh(dm);
      };
      this.propWhiteMesh = makePropBlades([0.93, 0.95, 0.98]);
      this.propRedMesh = makePropBlades([0.92, 0.20, 0.18]);
      this.propDiscWhiteMesh = makePropDisc([0.90, 0.94, 1.0]);
      this.propDiscRedMesh = makePropDisc([0.95, 0.28, 0.24]);
    }

    _ensureSiteMeshes(site, safety) {
      const key = JSON.stringify([site.protected_half_size, site.outer_half_size, site.buildings.length]);
      if (this._builtSiteKey === key) return;
      this._builtSiteKey = key;

      const bMesh = new MeshBuilder();
      // Courtyard Helipad at (0, 0, 0.06)
      bMesh.addCylinder(0, 0, 0.02, 0.10, 5.2, 5.2, 24, [0.22, 0.26, 0.31, 1.0], 0.0, true);
      bMesh.addRingDuct(0, 0, 0.08, 0.13, 4.1, 4.6, 24, [0.15, 0.82, 0.42, 1], [0.15, 0.82, 0.42, 1], [0.2, 0.92, 0.5, 1]);
      bMesh.addBox(-1.6, -1.0, -2.0, 2.0, 0.10, 0.14, [0.92, 0.95, 0.98, 1], 0.0);
      bMesh.addBox(1.0, 1.6, -2.0, 2.0, 0.10, 0.14, [0.92, 0.95, 0.98, 1], 0.0);
      bMesh.addBox(-1.6, 1.6, -0.35, 0.35, 0.10, 0.14, [0.92, 0.95, 0.98, 1], 0.0);

      // Industrial Site Structures
      for (const b of site.buildings) {
        const cx = (b.x_min + b.x_max) * 0.5;
        const cy = (b.y_min + b.y_max) * 0.5;
        const rx = (b.x_max - b.x_min) * 0.46;
        if (b.name.includes("Reactor")) {
          // Hyperbolic-style cooling tower + base hall
          bMesh.addBox(b.x_min, b.x_max, b.y_min, b.y_max, 0, 6.5, [0.36, 0.40, 0.45, 1], 0.0);
          bMesh.addCylinder(cx, cy, 6.5, b.height * 0.68, rx * 0.82, rx * 0.58, 20, [0.58, 0.61, 0.65, 1], 0.0, false);
          bMesh.addCylinder(cx, cy, b.height * 0.68, b.height, rx * 0.58, rx * 0.68, 20, [0.62, 0.65, 0.69, 1], 0.0, true);
          bMesh.addCylinder(cx, cy, b.height - 1.4, b.height - 0.3, rx * 0.66, rx * 0.69, 20, [0.85, 0.22, 0.20, 1], 0.0, false);
        } else if (b.name.includes("Tank")) {
          // Twin white cylindrical storage tanks
          bMesh.addCylinder(cx - 5.2, cy - 4.5, 0, b.height, 4.6, 4.6, 18, [0.78, 0.81, 0.85, 1], 0.0, true);
          bMesh.addCylinder(cx + 5.2, cy + 4.5, 0, b.height, 4.6, 4.6, 18, [0.78, 0.81, 0.85, 1], 0.0, true);
          bMesh.addCylinder(cx - 5.2, cy - 4.5, b.height * 0.6, b.height * 0.72, 4.68, 4.68, 18, [0.85, 0.42, 0.12, 1], 0.0, false);
          bMesh.addCylinder(cx + 5.2, cy + 4.5, b.height * 0.6, b.height * 0.72, 4.68, 4.68, 18, [0.85, 0.42, 0.12, 1], 0.0, false);
        } else {
          // Industrial block + roof trim + tinted window bands
          bMesh.addBox(b.x_min, b.x_max, b.y_min, b.y_max, 0, b.height, [0.38, 0.43, 0.50, 1], 0.0);
          bMesh.addBox(b.x_min - 0.3, b.x_max + 0.3, b.y_min - 0.3, b.y_max + 0.3, b.height - 0.8, b.height + 0.2, [0.24, 0.28, 0.34, 1], 0.0);
          for (let wz = 3.5; wz < b.height - 2.0; wz += 4.0) {
            bMesh.addBox(b.x_min - 0.12, b.x_max + 0.12, b.y_min + 1.2, b.y_max - 1.2, wz, wz + 1.5, [0.16, 0.34, 0.48, 1], 0.0);
          }
          if (b.name.includes("Control")) {
            this._radarPos = { x: cx, y: cy, z: b.height + 0.2 };
            bMesh.addCylinder(cx, cy, b.height + 0.2, b.height + 3.0, 0.8, 0.45, 8, [0.55, 0.60, 0.66, 1], 0.0, true);
          }
        }
      }
      this.buildingsMesh = this._uploadMesh(bMesh);

      // Rotating radar dish mesh
      const rMesh = new MeshBuilder();
      rMesh.addBox(-2.4, 2.4, -0.35, 0.35, 0.0, 1.4, [0.86, 0.90, 0.95, 1], 0.0, true);
      rMesh.addBox(-0.3, 0.3, 0.0, 1.4, 0.5, 0.9, [0.22, 0.75, 0.98, 1], 4.0, true);
      this.radarMesh = this._uploadMesh(rMesh);

      // Holographic Geofence Volume (Inner Protected Zone + subtle Outer Envelope posts)
      const gMesh = new MeshBuilder();
      const ph = site.protected_half_size;
      const pz = site.protected_max_alt;
      const wallCol = [0.95, 0.22, 0.24, 0.20];
      gMesh.addQuad([-ph, -ph, 0], [ph, -ph, 0], [ph, -ph, pz], [-ph, -ph, pz], wallCol, 3.0);
      gMesh.addQuad([ph, ph, 0], [-ph, ph, 0], [-ph, ph, pz], [ph, ph, pz], wallCol, 3.0);
      gMesh.addQuad([ph, -ph, 0], [ph, ph, 0], [ph, ph, pz], [ph, -ph, pz], wallCol, 3.0);
      gMesh.addQuad([-ph, ph, 0], [-ph, -ph, 0], [-ph, -ph, pz], [-ph, ph, pz], wallCol, 3.0);
      // Crisp glowing red corner & top beams
      const edgeCol = [1.0, 0.28, 0.28, 0.88];
      for (const [cx, cy] of [[-ph, -ph], [ph, -ph], [ph, ph], [-ph, ph]]) {
        gMesh.addBox(cx - 0.35, cx + 0.35, cy - 0.35, cy + 0.35, 0, pz, edgeCol, 4.0);
      }
      // Outer safety perimeter subtle cyan boundary markers
      const oh = site.outer_half_size;
      const cya = [0.22, 0.75, 0.98, 0.55];
      gMesh.addBox(-oh, oh, -oh - 0.4, -oh + 0.4, safety.max_alt - 0.5, safety.max_alt, cya, 4.0);
      gMesh.addBox(-oh, oh, oh - 0.4, oh + 0.4, safety.max_alt - 0.5, safety.max_alt, cya, 4.0);
      gMesh.addBox(-oh - 0.4, -oh + 0.4, -oh, oh, safety.max_alt - 0.5, safety.max_alt, cya, 4.0);
      gMesh.addBox(oh - 0.4, oh + 0.4, -oh, oh, safety.max_alt - 0.5, safety.max_alt, cya, 4.0);
      this.geofenceMesh = this._uploadMesh(gMesh);
    }

    _updateDynamicTrailsAndWaypoints(state) {
      if (!this.gl || !state) return;
      const gl = this.gl;
      const hist = (state.history && state.history.telemetry) || [];
      const latestT = state.latest ? state.latest.time_s : -1;
      const trailKey = `${hist.length}:${latestT}:${state.latest ? state.latest.e_k.toFixed(1) : 0}:${this.showGhost}`;

      if (trailKey !== this._lastTrailKey) {
        this._lastTrailKey = trailKey;
        const tm = new MeshBuilder();

        // 1. Glowing Purple 3D Ribbon Trail behind drone
        if (hist.length >= 2) {
          const ribbonHalfW = 0.55;
          for (let i = 1; i < hist.length; i++) {
            const a = hist[i - 1].p_reference;
            const b = hist[i].p_reference;
            const dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
            const dl = Math.hypot(dx, dy);
            const dl3 = Math.hypot(dx, dy, dz);
            if (dl3 < 0.02) continue;
            const nx = dl >= 0.02 ? (-dy / dl) * ribbonHalfW : ribbonHalfW;
            const ny = dl >= 0.02 ? (dx / dl) * ribbonHalfW : 0.0;
            const pCol = [0.76, 0.18, 0.96, 0.95]; // Vivid glowing magenta-purple!
            tm.addQuad(
              [a.x - nx, a.y - ny, a.z],
              [a.x + nx, a.y + ny, a.z],
              [b.x + nx, b.y + ny, b.z],
              [b.x - nx, b.y - ny, b.z],
              pCol, 4.0
            );
            // Vertical core fin so ribbon stays visible edge-on too
            tm.addQuad(
              [a.x, a.y, a.z - 0.25], [a.x, a.y, a.z + 0.25],
              [b.x, b.y, b.z + 0.25], [b.x, b.y, b.z - 0.25],
              [0.86, 0.38, 1.0, 0.92], 4.0
            );
          }

          // Dashed Red Spoofed/Reported Trail when diverging
          for (let i = 2; i < hist.length; i += 2) {
            if (hist[i].e_k < 2.2) continue;
            const a = hist[i - 1].p_reported;
            const b = hist[i].p_reported;
            const dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
            const dl = Math.hypot(dx, dy);
            if (Math.hypot(dx, dy, dz) < 0.02) continue;
            const nx = dl >= 0.02 ? (-dy / dl) * 0.32 : 0.32;
            const ny = dl >= 0.02 ? (dx / dl) * 0.32 : 0.0;
            tm.addQuad(
              [a.x - nx, a.y - ny, a.z], [a.x + nx, a.y + ny, a.z],
              [b.x + nx, b.y + ny, b.z], [b.x - nx, b.y - ny, b.z],
              [1.0, 0.30, 0.30, 0.85], 4.0
            );
          }
        }

        // Yellow e(k) tether beam between real drone and reported ghost drone
        if (state.latest && state.latest.e_k > 2.5 && this.showGhost) {
          const r = state.latest.p_reference, p = state.latest.p_reported;
          tm.addQuad(
            [r.x, r.y, r.z - 0.18], [r.x, r.y, r.z + 0.18],
            [p.x, p.y, p.z + 0.18], [p.x, p.y, p.z - 0.18],
            [1.0, 0.86, 0.15, 0.95], 4.0
          );
        }

        gl.bindBuffer(gl.ARRAY_BUFFER, this.dynTrail.vbo);
        const tArr = tm.toFloat32();
        gl.bufferData(gl.ARRAY_BUFFER, tArr, gl.DYNAMIC_DRAW);
        this.dynTrail.count = tArr.length / 11;
      }

      // 2. Planned Route & Waypoint Beacons (only rebuild when waypoints actually change)
      const wpKey = JSON.stringify(state.waypoints || []);
      if (wpKey !== this._lastWpKey) {
        this._lastWpKey = wpKey;
        const wm = new MeshBuilder();
        const s0 = state.config.site.default_start;
        const wps = [{ x: s0[0], y: s0[1], z: s0[2] }, ...(state.waypoints || [])];
        for (let i = 0; i < wps.length; i++) {
          const w = wps[i];
          if (i > 0) {
            const col = i === wps.length - 1 ? [0.18, 0.92, 0.48, 0.85] : [0.22, 0.76, 0.98, 0.80];
            wm.addRingDuct(w.x, w.y, w.z - 0.25, w.z + 0.25, 1.8, 2.3, 16, col, col, col);
            const gz = Math.max(WATER_LEVEL, terrainHeight(w.x, w.y));
            wm.addBox(w.x - 0.08, w.x + 0.08, w.y - 0.08, w.y + 0.08, gz, w.z - 0.25, [col[0], col[1], col[2], 0.35], 4.0);
          }
          if (i < wps.length - 1) {
            const n = wps[i + 1];
            const segs = 12;
            for (let s = 0; s < segs; s += 2) {
              const t0 = s / segs, t1 = (s + 1) / segs;
              const ax = lerp(w.x, n.x, t0), ay = lerp(w.y, n.y, t0), az = lerp(w.z, n.z, t0);
              const bx = lerp(w.x, n.x, t1), by = lerp(w.y, n.y, t1), bz = lerp(w.z, n.z, t1);
              wm.addQuad([ax, ay, az - 0.12], [ax, ay, az + 0.12], [bx, by, bz + 0.12], [bx, by, bz - 0.12], [0.55, 0.78, 0.96, 0.55], 4.0);
            }
          }
        }
        gl.bindBuffer(gl.ARRAY_BUFFER, this.dynWaypoints.vbo);
        const wArr = wm.toFloat32();
        gl.bufferData(gl.ARRAY_BUFFER, wArr, gl.DYNAMIC_DRAW);
        this.dynWaypoints.count = wArr.length / 11;
      }
    }

    _bindEvents() {
      this.canvas.addEventListener("mousedown", (e) => {
        if (this.wpPlaceMode && e.button === 0 && !e.shiftKey) {
          this._handleWaypointClick(e);
          return;
        }
        if (this.mouseSteerEnabled && document.pointerLockElement !== this.canvas && e.button === 0) {
          this.canvas.requestPointerLock();
          return;
        }
        this.dragging = true;
        this.panning = e.shiftKey || e.button === 2;
        this.lastX = e.clientX;
        this.lastY = e.clientY;
      });
      window.addEventListener("mouseup", () => { this.dragging = false; });
      window.addEventListener("mousemove", (e) => {
        if (document.pointerLockElement === this.canvas) {
          this._pendingMouseDeltaX = clamp(this._pendingMouseDeltaX + e.movementX, -180, 180);
          this._chasePitchOffset = clamp(this._chasePitchOffset - e.movementY * 0.015, -4.0, 6.0);
          return;
        }
        if (!this.dragging) return;
        const dx = e.clientX - this.lastX;
        const dy = e.clientY - this.lastY;
        this.lastX = e.clientX;
        this.lastY = e.clientY;
        if (this.cameraMode === "free") {
          this.freeYaw -= dx * 0.005;
          this.freePitch = clamp(this.freePitch - dy * 0.005, -1.42, 1.42);
        } else if (this.panning) {
          if (this.cameraMode !== "orbit") {
            this.cameraMode = "orbit";
            if (this.onCameraModeChange) this.onCameraModeChange("orbit");
          }
          const s = this.dist * 0.0018;
          this.target.x -= (-dx * Math.sin(this.yaw) + dy * Math.cos(this.yaw)) * s;
          this.target.y -= (dx * Math.cos(this.yaw) + dy * Math.sin(this.yaw)) * s;
        } else {
          if (this.cameraMode === "chase") {
            this.cameraMode = "orbit";
            if (this.state && this.state.latest) {
              const p = this.state.latest.p_reference;
              this.target = { x: p.x, y: p.y, z: p.z };
              this.dist = 32.0;
            }
            if (this.onCameraModeChange) this.onCameraModeChange("orbit");
          }
          this.yaw -= dx * 0.0065;
          this.pitch = clamp(this.pitch + dy * 0.0065, 0.06, 1.46);
        }
      });
      this.canvas.addEventListener("wheel", (e) => {
        e.preventDefault();
        if (this.cameraMode === "chase") {
          this.chaseDist = clamp(this.chaseDist * (e.deltaY > 0 ? 1.1 : 0.9), 7.0, 28.0);
          return;
        }
        this.dist = clamp(this.dist * (e.deltaY > 0 ? 1.12 : 0.89), 8.0, 460.0);
      }, { passive: false });
      this.canvas.addEventListener("contextmenu", (e) => e.preventDefault());

      window.addEventListener("keydown", (e) => {
        if (["INPUT", "SELECT", "TEXTAREA"].includes(document.activeElement.tagName)) return;
        this.camKeys.add(e.key.toLowerCase());
      });
      window.addEventListener("keyup", (e) => {
        this.camKeys.delete(e.key.toLowerCase());
      });
    }

    _handleWaypointClick(e) {
      if (!this._lastVP) return;
      const rect = this.canvas.getBoundingClientRect();
      const nx = ((e.clientX - rect.left) / rect.width) * 2 - 1;
      const ny = 1 - ((e.clientY - rect.top) / rect.height) * 2;
      let best = null, bestErr = 1e9;
      for (let x = -140; x <= 140; x += 4) {
        for (let y = -140; y <= 140; y += 4) {
          const z = Math.max(18, terrainHeight(x, y) + 12);
          const m = this._lastVP;
          const w = m[3] * x + m[7] * y + m[11] * z + m[15];
          if (w <= 0.1) continue;
          const sx = (m[0] * x + m[4] * y + m[8] * z + m[12]) / w;
          const sy = (m[1] * x + m[5] * y + m[9] * z + m[13]) / w;
          const err = Math.hypot(sx - nx, sy - ny);
          if (err < bestErr) { bestErr = err; best = [x, y, Math.round(z)]; }
        }
      }
      if (best && bestErr < 0.12 && this.onAddWaypoint) {
        this.onAddWaypoint(best);
      }
    }

    setCameraMode(mode) {
      this.cameraMode = mode;
      if (mode === "chase") {
        this._chaseEye = null;
        this._chaseLook = null;
      } else if (mode === "free" && this.state && this.state.latest) {
        const p = this.state.latest.p_reference;
        const yawR = (this.state.latest.attitude.yaw_deg * Math.PI) / 180;
        this.freeEye = { x: p.x - Math.cos(yawR) * 18, y: p.y - Math.sin(yawR) * 18, z: p.z + 8 };
        this.freeYaw = yawR;
        this.freePitch = -0.22;
      } else if (mode === "orbit") {
        this.target = { x: -25, y: -18, z: 12 };
        this.dist = 155.0;
        this.pitch = 0.46;
        this.yaw = -2.35;
      } else if (mode === "top") {
        this.target = { x: -15, y: -15, z: 0 };
        this.dist = 285.0;
      }
    }

    consumeMouseYawRate() {
      const rate = clamp(-this._pendingMouseDeltaX * 3.4, -120, 120);
      this._pendingMouseDeltaX *= 0.25;
      if (Math.abs(this._pendingMouseDeltaX) < 0.25) this._pendingMouseDeltaX = 0;
      return rate;
    }

    _stepSmoothPose(dt) {
      const l = this.state && this.state.latest;
      if (!l) return;
      const v = l.velocity || { x: 0, y: 0, z: 0 };
      const blend = clamp(dt * 14.0, 0.08, 1.0);
      if (!this._smoothRef || Math.hypot(l.p_reference.x - this._smoothRef.x, l.p_reference.y - this._smoothRef.y) > 25) {
        this._smoothRef = { ...l.p_reference };
        this._smoothRep = { ...l.p_reported };
        this._smoothAtt = { ...l.attitude };
        return;
      }
      // Dead-reckon by velocity + smooth correction toward latest authoritative physics state
      this._smoothRef.x = lerp(this._smoothRef.x + v.x * dt * 0.65, l.p_reference.x, blend);
      this._smoothRef.y = lerp(this._smoothRef.y + v.y * dt * 0.65, l.p_reference.y, blend);
      this._smoothRef.z = lerp(this._smoothRef.z + v.z * dt * 0.65, l.p_reference.z, blend);

      this._smoothRep.x = lerp(this._smoothRep.x, l.p_reported.x, blend);
      this._smoothRep.y = lerp(this._smoothRep.y, l.p_reported.y, blend);
      this._smoothRep.z = lerp(this._smoothRep.z, l.p_reported.z, blend);

      this._smoothAtt.roll_deg = lerp(this._smoothAtt.roll_deg, l.attitude.roll_deg, blend);
      this._smoothAtt.pitch_deg = lerp(this._smoothAtt.pitch_deg, l.attitude.pitch_deg, blend);
      let dyaw = ((l.attitude.yaw_deg - this._smoothAtt.yaw_deg + 540) % 360) - 180;
      this._smoothAtt.yaw_deg = (this._smoothAtt.yaw_deg + dyaw * blend + 360) % 360;
    }

    getCameraPose(dt) {
      const latest = this.state && this.state.latest;
      const pSmooth = this._smoothRef || (latest && latest.p_reference);
      const attSmooth = this._smoothAtt || (latest && latest.attitude);
      if (this.cameraMode === "free") {
        const manualMode = this.state && this.state.pilot_session;
        if (!manualMode) {
          const spd = (this.camKeys.has("shift") ? 75 : 35) * dt;
          const fx = Math.cos(this.freePitch) * Math.cos(this.freeYaw);
          const fy = Math.cos(this.freePitch) * Math.sin(this.freeYaw);
          const fz = Math.sin(this.freePitch);
          const rx = Math.sin(this.freeYaw), ry = -Math.cos(this.freeYaw);
          if (this.camKeys.has("w")) { this.freeEye.x += fx * spd; this.freeEye.y += fy * spd; this.freeEye.z += fz * spd; }
          if (this.camKeys.has("s")) { this.freeEye.x -= fx * spd; this.freeEye.y -= fy * spd; this.freeEye.z -= fz * spd; }
          if (this.camKeys.has("d")) { this.freeEye.x += rx * spd; this.freeEye.y += ry * spd; }
          if (this.camKeys.has("a")) { this.freeEye.x -= rx * spd; this.freeEye.y -= ry * spd; }
          if (this.camKeys.has("e")) { this.freeEye.z += spd; }
          if (this.camKeys.has("q")) { this.freeEye.z = Math.max(terrainHeight(this.freeEye.x, this.freeEye.y) + 2.0, this.freeEye.z - spd); }
        }
        const fx = Math.cos(this.freePitch) * Math.cos(this.freeYaw);
        const fy = Math.cos(this.freePitch) * Math.sin(this.freeYaw);
        const fz = Math.sin(this.freePitch);
        return {
          eye: { ...this.freeEye },
          look: { x: this.freeEye.x + fx * 20, y: this.freeEye.y + fy * 20, z: this.freeEye.z + fz * 20 },
          up: { x: 0, y: 0, z: 1 },
        };
      }

      if (this.cameraMode === "chase" && pSmooth && attSmooth) {
        const p = pSmooth;
        const yawR = (attSmooth.yaw_deg * Math.PI) / 180;
        const cd = this.chaseDist;
        const ex = p.x - Math.cos(yawR) * cd + Math.sin(yawR) * (cd * 0.15);
        const ey = p.y - Math.sin(yawR) * cd - Math.cos(yawR) * (cd * 0.15);
        const minCamZ = Math.max(terrainHeight(ex, ey) + 2.6, terrainHeight(p.x, p.y) + 2.0, WATER_LEVEL + 2.0);
        const desiredEye = {
          x: ex,
          y: ey,
          z: Math.max(minCamZ, p.z + cd * 0.42 + this._chasePitchOffset),
        };
        const desiredLook = {
          x: p.x + Math.cos(yawR) * 15.0,
          y: p.y + Math.sin(yawR) * 15.0,
          z: p.z - 1.8 - this._chasePitchOffset * 0.6,
        };
        const sm = clamp(dt * 11.0, 0.08, 1.0);
        if (!this._chaseEye) {
          this._chaseEye = { ...desiredEye };
          this._chaseLook = { ...desiredLook };
        } else {
          this._chaseEye.x = lerp(this._chaseEye.x, desiredEye.x, sm);
          this._chaseEye.y = lerp(this._chaseEye.y, desiredEye.y, sm);
          this._chaseEye.z = lerp(this._chaseEye.z, desiredEye.z, sm);
          this._chaseLook.x = lerp(this._chaseLook.x, desiredLook.x, sm);
          this._chaseLook.y = lerp(this._chaseLook.y, desiredLook.y, sm);
          this._chaseLook.z = lerp(this._chaseLook.z, desiredLook.z, sm);
        }
        return { eye: this._chaseEye, look: this._chaseLook, up: { x: 0, y: 0, z: 1 } };
      }

      if (this.cameraMode === "fpv" && pSmooth && attSmooth) {
        const p = pSmooth;
        const yawR = (attSmooth.yaw_deg * Math.PI) / 180;
        const pitchR = (attSmooth.pitch_deg * Math.PI) / 180;
        return {
          eye: { x: p.x + Math.cos(yawR) * 1.4, y: p.y + Math.sin(yawR) * 1.4, z: p.z + 0.35 },
          look: {
            x: p.x + Math.cos(yawR) * 45,
            y: p.y + Math.sin(yawR) * 45,
            z: p.z - Math.sin(pitchR) * 25 - 2.5,
          },
          up: { x: 0, y: 0, z: 1 },
        };
      }

      if (this.cameraMode === "top") {
        return {
          eye: { x: this.target.x, y: this.target.y - 0.01, z: this.dist },
          look: { x: this.target.x, y: this.target.y, z: 0 },
          up: { x: 0, y: 1, z: 0 },
        };
      }

      // Orbit mode
      const ex = this.target.x + this.dist * Math.cos(this.pitch) * Math.cos(this.yaw);
      const ey = this.target.y + this.dist * Math.cos(this.pitch) * Math.sin(this.yaw);
      const ez = Math.max(terrainHeight(ex, ey) + 2.5, this.target.z + this.dist * Math.sin(this.pitch));
      return { eye: { x: ex, y: ey, z: ez }, look: this.target, up: { x: 0, y: 0, z: 1 } };
    }

    render(state) {
      if (state !== undefined) {
        this.state = state;
        if (state && state.config) {
          this._ensureSiteMeshes(state.config.site, state.config.safety);
          this._updateDynamicTrailsAndWaypoints(state);
        }
      }
    }

    _drawMesh(mesh, modelMat, alpha = 1.0) {
      if (!mesh || mesh.count === 0) return;
      const gl = this.gl;
      gl.uniformMatrix4fv(this.worldLocs.uModel, false, modelMat);
      gl.uniform1f(this.worldLocs.uGlobalAlpha, alpha);
      gl.bindVertexArray(mesh.vao);
      gl.drawArrays(gl.TRIANGLES, 0, mesh.count);
    }

    _drawDroneInstance(pos, att, rpms, scale, isGhost, discsOnly = false) {
      const yawR = (att.yaw_deg * Math.PI) / 180;
      const pitchR = (att.pitch_deg * Math.PI) / 180;
      const rollR = (att.roll_deg * Math.PI) / 180;

      // Model matrix: Translate(pos) * RotateZ(yaw) * RotateY(pitch) * RotateX(roll) * Scale(scale)
      let baseM = mat4Multiply(mat4Translate(pos.x, pos.y, pos.z), mat4RotateZ(yawR));
      baseM = mat4Multiply(baseM, mat4RotateY(pitchR));
      baseM = mat4Multiply(baseM, mat4RotateX(rollR));
      const bodyM = mat4Multiply(baseM, mat4Scale(scale, scale, scale));

      const armD = 0.78;
      const hubs = [[armD, armD], [armD, -armD], [-armD, -armD], [-armD, armD]];

      if (discsOnly) {
        for (let i = 0; i < 4; i++) {
          const [hx, hy] = hubs[i];
          const pm = mat4Multiply(bodyM, mat4Translate(hx, hy, 0.02));
          this._drawMesh(i < 2 ? this.propDiscWhiteMesh : this.propDiscRedMesh, pm, 1.0);
        }
        return;
      }

      this._drawMesh(isGhost ? this.droneGhostMesh : this.droneBodyMesh, bodyM, 1.0);
      if (isGhost) return;

      for (let i = 0; i < 4; i++) {
        const [hx, hy] = hubs[i];
        let pm = mat4Multiply(bodyM, mat4Translate(hx, hy, 0.02));
        pm = mat4Multiply(pm, mat4RotateZ(this._propAngles[i]));
        this._drawMesh(i < 2 ? this.propWhiteMesh : this.propRedMesh, pm, 1.0);
      }
    }

    _startRenderLoop() {
      const tick = (nowMs) => {
        const dt = clamp((nowMs - this._lastFrameMs) / 1000, 0.001, 0.1);
        this._lastFrameMs = nowMs;
        this._renderFrame(nowMs / 1000, dt);
        requestAnimationFrame(tick);
      };
      requestAnimationFrame(tick);
    }

    _renderFrame(timeSec, dt) {
      const gl = this.gl;
      if (!gl || this.canvas.clientWidth === 0 || this.canvas.clientHeight === 0) return;

      // Match HiDPI display backing buffer
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const cw = Math.max(300, Math.floor(this.canvas.clientWidth * dpr));
      const ch = Math.max(200, Math.floor(this.canvas.clientHeight * dpr));
      if (this.canvas.width !== cw || this.canvas.height !== ch) {
        this.canvas.width = cw;
        this.canvas.height = ch;
      }
      gl.viewport(0, 0, cw, ch);

      this._stepSmoothPose(dt);
      const { eye, look, up } = this.getCameraPose(dt);
      this.currentCam = { eye, look };
      const aspect = cw / ch;
      const proj = mat4Perspective(0.92, aspect, 0.6, 1200.0);
      const view = mat4LookAt(eye, look, up);
      const vp = mat4Multiply(proj, view);
      this._lastVP = vp;

      const sunDir = [0.52, -0.44, 0.73];

      // 1. Sky Dome Fullscreen Pass
      gl.disable(gl.DEPTH_TEST);
      gl.depthMask(false);
      gl.useProgram(this.skyProg);
      let fx = look.x - eye.x, fy = look.y - eye.y, fz = look.z - eye.z;
      const fl = Math.hypot(fx, fy, fz) || 1;
      fx /= fl; fy /= fl; fz /= fl;
      let rx = fy * up.z - fz * up.y, ry = fz * up.x - fx * up.z, rz = fx * up.y - fy * up.x;
      const rl = Math.hypot(rx, ry, rz) || 1;
      rx /= rl; ry /= rl; rz /= rl;
      const ux = ry * fz - rz * fy, uy = rz * fx - rx * fz, uz = rx * fy - ry * fx;

      gl.uniform3f(this.skyLocs.uCamFwd, fx, fy, fz);
      gl.uniform3f(this.skyLocs.uCamRight, rx, ry, rz);
      gl.uniform3f(this.skyLocs.uCamUp, ux, uy, uz);
      gl.uniform1f(this.skyLocs.uAspect, aspect);
      gl.uniform3fv(this.skyLocs.uSunDir, sunDir);
      gl.bindVertexArray(this.skyVao);
      gl.drawArrays(gl.TRIANGLES, 0, 3);

      // 2. Opaque 3D World Pass
      gl.enable(gl.DEPTH_TEST);
      gl.depthMask(true);
      gl.clear(gl.DEPTH_BUFFER_BIT);
      gl.disable(gl.BLEND);

      gl.useProgram(this.worldProg);
      gl.uniformMatrix4fv(this.worldLocs.uViewProj, false, vp);
      gl.uniform3f(this.worldLocs.uEyePos, eye.x, eye.y, eye.z);
      gl.uniform3fv(this.worldLocs.uSunDir, sunDir);
      gl.uniform1f(this.worldLocs.uTime, timeSec);

      const ident = mat4Identity();
      this._drawMesh(this.terrainMesh, ident);
      this._drawMesh(this.treeMesh, ident);
      if (this.buildingsMesh) this._drawMesh(this.buildingsMesh, ident);
      if (this.radarMesh && this._radarPos) {
        const rm = mat4Multiply(
          mat4Translate(this._radarPos.x, this._radarPos.y, this._radarPos.z + 2.8),
          mat4RotateZ(timeSec * 1.4)
        );
        this._drawMesh(this.radarMesh, rm);
      }

      // Spin propellers according to live motor RPMs
      const l = this.state && this.state.latest;
      const rpms = (l && l.motor_rpms) || [5200, 5200, 5200, 5200];
      const spinDirs = [-1, 1, -1, 1];
      for (let i = 0; i < 4; i++) {
        this._propAngles[i] = (this._propAngles[i] + spinDirs[i] * (rpms[i] * 0.0045) * dt * 60) % (Math.PI * 2);
      }

      let droneScale = 1.55;
      const showOwnDrone = Boolean(l) && this.cameraMode !== "fpv";
      if (showOwnDrone) {
        const pDraw = this._smoothRef || l.p_reference;
        const attDraw = this._smoothAtt || l.attitude;
        const dCam = Math.hypot(eye.x - pDraw.x, eye.y - pDraw.y, eye.z - pDraw.z);
        droneScale = clamp(1.55 + dCam * 0.008, 1.55, 3.8);
        this._drawDroneInstance(pDraw, attDraw, rpms, droneScale, false, false);
      }

      // 3. Translucent & Emissive Pass (Water, Rotor Blur Discs, Trails, Waypoints, Ghost Drone, Geofence)
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);

      this._drawMesh(this.waterMesh, ident);
      if (showOwnDrone) {
        const pDraw = this._smoothRef || l.p_reference;
        const attDraw = this._smoothAtt || l.attitude;
        this._drawDroneInstance(pDraw, attDraw, rpms, droneScale, false, true);
      }
      this._drawMesh(this.dynWaypoints, ident);
      this._drawMesh(this.dynTrail, ident);

      if (l && this.showGhost && l.e_k > 2.5) {
        const repDraw = this._smoothRep || l.p_reported;
        const attDraw = this._smoothAtt || l.attitude;
        const dCam = Math.hypot(eye.x - repDraw.x, eye.y - repDraw.y, eye.z - repDraw.z);
        const gScale = clamp(1.55 + dCam * 0.008, 1.55, 3.8);
        this._drawDroneInstance(repDraw, attDraw, rpms, gScale, true);
      }

      if (this.geofenceMesh && this.showGeofence) {
        this._drawMesh(this.geofenceMesh, ident);
      }

      gl.depthMask(true);
      gl.disable(gl.BLEND);
    }
  }

  Viewport3D.terrainHeight = terrainHeight;
  Viewport3D.roadDistance = roadDistance;
  Viewport3D.WATER_LEVEL = WATER_LEVEL;
  window.Viewport3D = Viewport3D;
})();
