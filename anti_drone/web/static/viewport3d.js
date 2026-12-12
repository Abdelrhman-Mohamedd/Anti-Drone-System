/* Offline WebGL 2.0 New York I-95 Geographic Environment, Real-Time Sun Shadows & Studio PBR Quadrotor Engine
 * Zero external libraries — runs 100% offline on GPU via WebGL2 (#version 300 es) with:
 *   - 83,712-triangle Studio Drone mesh + 4x 2048x2048 PBR Atlases (Diffuse, SpecGloss, Normal, AO)
 *   - 2048x2048 Real-Time Directional Sun Shadow Mapping with 9-tap Poisson PCF soft shadows
 *   - Physically-Based Cook-Torrance GGX BRDF + Analytic Sky/Coastal IBL + ACES Filmic Tone Mapping
 */
(function () {
  "use strict";

  // ---------- Deterministic Procedural Math ----------
  function fract(x) { return x - Math.floor(x); }
  function lerp(a, b, t) { return a + (b - a) * t; }
  function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }

  // Shared ENU frame: x east, y north, z up. The physics ground is z=0.
  const NY_ORIGIN = [-73.9385, 40.8472]; // [lon, lat] NYC I-95 Trans-Manhattan Expressway
  const ORIGIN = NY_ORIGIN;
  const METERS_PER_DEGREE = 111319.490793;
  let ACTIVE_ORIGIN = NY_ORIGIN;
  let WORLD_DATA = null;
  const WATER_LEVEL = -1.2;

  function toGeographic(x, y) {
    const origin = (WORLD_DATA && Array.isArray(WORLD_DATA.origin) && WORLD_DATA.origin.length >= 2)
      ? WORLD_DATA.origin
      : ACTIVE_ORIGIN;
    const cosLat = Math.cos((origin[1] * Math.PI) / 180);
    return {
      lon: origin[0] + x / (METERS_PER_DEGREE * cosLat),
      lat: origin[1] + y / METERS_PER_DEGREE,
    };
  }

  function toLocal(lon, lat) {
    const origin = (WORLD_DATA && Array.isArray(WORLD_DATA.origin) && WORLD_DATA.origin.length >= 2)
      ? WORLD_DATA.origin
      : ACTIVE_ORIGIN;
    const cosLat = Math.cos((origin[1] * Math.PI) / 180);
    return {
      x: (lon - origin[0]) * METERS_PER_DEGREE * cosLat,
      y: (lat - origin[1]) * METERS_PER_DEGREE,
    };
  }

  let indexedTerrain, terrainCells;
  function terrainHeight(x, y) {
    const faces = WORLD_DATA?.terrain_triangles;
    if (!faces) return 0;
    if (faces !== indexedTerrain) {
      indexedTerrain = faces;
      terrainCells = new Map();
      for (const [a,b,c] of faces) {
        const dx = b[0]-a[0], dy = b[1]-a[1], ex = c[0]-a[0], ey = c[1]-a[1];
        const det = dx*ey-dy*ex;
        if (Math.abs(det)<1e-7) continue;
        const face = [a,ey/det,-ex/det,-dy/det,dx/det,b[2]-a[2],c[2]-a[2]];
        for (let i=Math.floor(Math.min(a[0],b[0],c[0])/32); i<=Math.floor(Math.max(a[0],b[0],c[0])/32); i++) {
          for (let j=Math.floor(Math.min(a[1],b[1],c[1])/32); j<=Math.floor(Math.max(a[1],b[1],c[1])/32); j++) {
            const key = i+','+j;
            if (!terrainCells.has(key)) terrainCells.set(key, []);
            terrainCells.get(key).push(face);
          }
        }
      }
    }
    let height = 0;
    const nearby = terrainCells.get(Math.floor(x/32)+','+Math.floor(y/32));
    if (nearby) for (const [a,ux,uy,vx,vy,dz,ez] of nearby) {
      const u = (x-a[0])*ux+(y-a[1])*uy, v = (x-a[0])*vx+(y-a[1])*vy;
      if (u>=-1e-7 && v>=-1e-7 && u+v<=1.0000001) height = Math.max(height,a[2]+u*dz+v*ez);
    }
    return height;
  }

  function frustumPlanes(matrix) {
    const planes = [];
    for (let axis=0; axis<3; axis++) {
      for (const sign of [-1,1]) {
        planes.push([0,4,8,12].map(i => matrix[i+3] + sign*matrix[i+axis]));
      }
    }
    return planes;
  }

  function outsideFrustum(bounds, planes) {
    return bounds && planes.some(([x,y,z,d]) =>
      x*bounds[x<0?0:3] + y*bounds[y<0?1:4] + z*bounds[z<0?2:5] + d < 0);
  }

  function roadDistance(x, y) {
    let best = Infinity;
    for (const road of WORLD_DATA?.roads || []) {
      for (let i = 1; i < road.points.length; i++) {
        const a = road.points[i - 1], b = road.points[i];
        const dx = b[0] - a[0], dy = b[1] - a[1];
        const t = clamp(((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy || 1), 0, 1);
        best = Math.min(best, Math.hypot(x - a[0] - t * dx, y - a[1] - t * dy));
      }
    }
    return best;
  }

  function polylineDistance(x, y, pts) {
    if (!pts || pts.length < 2) return 25.0;
    let best = Infinity;
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i];
      const dx = b[0] - a[0], dy = b[1] - a[1];
      const t = clamp(((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy || 1), 0, 1);
      best = Math.min(best, Math.hypot(x - a[0] - t * dx, y - a[1] - t * dy));
    }
    return best;
  }

  // Ear clipping keeps concave real footprints intact in physical metre units.
  function polygonTriangles(raw) {
    let points = raw.filter((p, i) => i === 0 || Math.hypot(p[0] - raw[i - 1][0], p[1] - raw[i - 1][1]) > 0.005);
    if (points.length > 2 && Math.hypot(points[0][0] - points.at(-1)[0], points[0][1] - points.at(-1)[1]) < 0.005) points.pop();
    const area = points.reduce((a, p, i) => {
      const q = points[(i + 1) % points.length];
      return a + p[0] * q[1] - q[0] * p[1];
    }, 0);
    if (area < 0) points.reverse();
    const ids = points.map((_, i) => i), result = [];
    const cross = (a, b, c) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    let guard = points.length * points.length;
    while (ids.length > 3 && guard-- > 0) {
      let found = false;
      for (let i = 0; i < ids.length; i++) {
        const ai = ids[(i + ids.length - 1) % ids.length], bi = ids[i], ci = ids[(i + 1) % ids.length];
        const a = points[ai], b = points[bi], c = points[ci];
        if (cross(a, b, c) <= 0.00001) continue;
        if (ids.some((j) => j !== ai && j !== bi && j !== ci && cross(a, b, points[j]) >= -0.00001 && cross(b, c, points[j]) >= -0.00001 && cross(c, a, points[j]) >= -0.00001)) continue;
        result.push([a, b, c]); ids.splice(i, 1); found = true; break;
      }
      if (!found) break;
    }
    if (ids.length === 3) result.push(ids.map((i) => points[i]));
    return { points, triangles: result };
  }

  function addPolygon(mesh, polygon, z, color, material = 0) {
    for (const tri of polygonTriangles(polygon).triangles) {
      mesh.addTri(...tri.map((p) => [p[0], p[1], z]), color, material);
    }
  }

  function addStrip(mesh, a, b, width, z, color, material = 0) {
    const d = Math.hypot(b[0] - a[0], b[1] - a[1]);
    if (d < 0.01) return;
    const nx = -(b[1] - a[1]) / d * width / 2, ny = (b[0] - a[0]) / d * width / 2;
    mesh.addQuad([a[0] + nx, a[1] + ny, z], [a[0] - nx, a[1] - ny, z], [b[0] - nx, b[1] - ny, z], [b[0] + nx, b[1] + ny, z], color, material);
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

  function mat4Ortho(left, right, bottom, top, near, far) {
    const m = new Float32Array(16);
    const rl = 1.0 / (right - left);
    const tb = 1.0 / (top - bottom);
    const fn = 1.0 / (far - near);
    m[0] = 2.0 * rl;
    m[5] = 2.0 * tb;
    m[10] = -2.0 * fn;
    m[12] = -(right + left) * rl;
    m[13] = -(top + bottom) * tb;
    m[14] = -(far + near) * fn;
    m[15] = 1.0;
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
      this.addQuad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1], col, matId);
      if (includeBottom) {
        this.addQuad([x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [x0, y0, z0], col, matId);
      }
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
        this.addQuad(
          [cx + c0 * rOuter, cy + s0 * rOuter, z0],
          [cx + c1 * rOuter, cy + s1 * rOuter, z0],
          [cx + c1 * rOuter, cy + s1 * rOuter, z1],
          [cx + c0 * rOuter, cy + s0 * rOuter, z1],
          colOuter, 0.0
        );
        this.addQuad(
          [cx + c1 * rInner, cy + s1 * rInner, z0],
          [cx + c0 * rInner, cy + s0 * rInner, z0],
          [cx + c0 * rInner, cy + s0 * rInner, z1],
          [cx + c1 * rInner, cy + s1 * rInner, z1],
          colInner, 0.0
        );
        this.addQuad(
          [cx + c0 * rInner, cy + s0 * rInner, z1],
          [cx + c0 * rOuter, cy + s0 * rOuter, z1],
          [cx + c1 * rOuter, cy + s1 * rOuter, z1],
          [cx + c1 * rInner, cy + s1 * rInner, z1],
          colTop, 0.0
        );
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

  // ---------- GLSL Shared Tone-Mapping & Atmosphere Snippets ----------
  const GLSL_COMMON = `
  vec3 acesToneMap(vec3 x) {
    const float a = 2.51;
    const float b = 0.03;
    const float c = 2.43;
    const float d = 0.59;
    const float e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
  }
  vec3 linearToSrgb(vec3 c) {
    return pow(max(c, vec3(0.0)), vec3(1.0 / 2.2));
  }
  vec3 evalSkyRadiance(vec3 dir, vec3 sun) {
    float z = clamp(dir.z, -0.25, 1.0);
    vec3 zenith = vec3(0.065, 0.215, 0.54);
    vec3 horizon = vec3(0.54, 0.68, 0.78);
    vec3 groundBounce = vec3(0.26, 0.25, 0.21);
    vec3 sky = z >= 0.0
      ? mix(horizon, zenith, pow(z, 0.52))
      : mix(horizon, groundBounce, clamp(-z * 3.5, 0.0, 1.0));
    float sunDot = max(dot(dir, sun), 0.0);
    sky += vec3(1.55, 1.28, 0.92) * (pow(sunDot, 520.0) * 3.2 + pow(sunDot, 22.0) * 0.28 + pow(sunDot, 4.0) * 0.07);
    return sky;
  }
  `;

  const SHADOW_VS = `#version 300 es
  precision highp float;
  layout(location = 0) in vec3 aPos;
  layout(location = 3) in vec2 aUV;
  uniform mat4 uLightVP;
  uniform mat4 uModel;
  out vec2 vUV;
  void main() {
    vUV = aUV;
    gl_Position = uLightVP * (uModel * vec4(aPos, 1.0));
  }`;

  const SHADOW_FS = `#version 300 es
  precision highp float;
  in vec2 vUV;
  uniform int uUseAlphaCut;
  uniform sampler2D uTexBase;
  void main() {
    if (uUseAlphaCut == 1 && texture(uTexBase, vUV).a < 0.35) {
      discard;
    }
  }`;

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
  ${GLSL_COMMON}
  float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
  float noise(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1.0, 0.0)), u.x),
               mix(hash(i + vec2(0.0, 1.0)), hash(i + vec2(1.0, 1.0)), u.x), u.y);
  }
  float fbm(vec2 p) {
    float v = 0.0, a = 0.5;
    for (int i = 0; i < 4; i++) { v += a * noise(p); p *= 2.03; a *= 0.5; }
    return v;
  }
  void main() {
    float fovScale = tan(0.46);
    vec3 dir = normalize(uCamFwd + vUV.x * uAspect * fovScale * uCamRight + vUV.y * fovScale * uCamUp);
    vec3 sun = normalize(uSunDir);
    vec3 hdr = evalSkyRadiance(dir, sun);
    // Subtle high-altitude coastal cirrus wisps
    if (dir.z > 0.04) {
      vec2 cloudUV = dir.xy / (dir.z + 0.18) * 1.35;
      float c = fbm(cloudUV + vec2(2.4, -1.1));
      float wisps = smoothstep(0.56, 0.82, c) * smoothstep(0.04, 0.28, dir.z) * 0.26;
      hdr = mix(hdr, vec3(1.08, 1.05, 1.00), wisps);
    }
    fragColor = vec4(linearToSrgb(acesToneMap(hdr)), 1.0);
  }`;

  const WORLD_VS = `#version 300 es
  precision highp float;
  layout(location = 0) in vec3 aPos;
  layout(location = 1) in vec3 aNormal;
  layout(location = 2) in vec4 aColor;
  layout(location = 3) in float aMatId;

  uniform mat4 uViewProj;
  uniform mat4 uModel;
  uniform mat4 uLightVP;

  out vec3 vWorldPos;
  out vec3 vNormal;
  out vec4 vColor;
  out float vMatId;
  out vec4 vShadowCoord;

  void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vNormal = normalize(mat3(uModel) * aNormal);
    vColor = aColor;
    vMatId = aMatId;
    vShadowCoord = uLightVP * wp;
    gl_Position = uViewProj * wp;
  }`;

  const WORLD_FS = `#version 300 es
  precision highp float;
  precision highp sampler2DShadow;

  in vec3 vWorldPos;
  in vec3 vNormal;
  in vec4 vColor;
  in float vMatId;
  in vec4 vShadowCoord;

  uniform vec3 uEyePos;
  uniform vec3 uSunDir;
  uniform float uTime;
  uniform float uGlobalAlpha;
  uniform sampler2DShadow uShadowMap;
  uniform float uShadowRadius;

  out vec4 fragColor;
  ${GLSL_COMMON}

  float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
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

  const vec2 poisson[9] = vec2[9](
    vec2(0.0, 0.0),
    vec2(-0.70, -0.45), vec2(0.72, -0.38),
    vec2(-0.35, 0.76),  vec2(0.48, 0.68),
    vec2(-0.88, 0.22),  vec2(0.86, 0.18),
    vec2(-0.14, -0.88), vec2(0.19, -0.84)
  );

  float sampleSunShadow(vec3 N, vec3 sun) {
    vec3 proj = vShadowCoord.xyz / max(vShadowCoord.w, 1e-5) * 0.5 + 0.5;
    if (proj.x <= 0.01 || proj.x >= 0.99 || proj.y <= 0.01 || proj.y >= 0.99 || proj.z >= 0.998) {
      return 1.0;
    }
    float edgeFade = smoothstep(0.01, 0.08, min(min(proj.x, 1.0 - proj.x), min(proj.y, 1.0 - proj.y)));
    float ndl = max(dot(N, sun), 0.0);
    float bias = clamp(0.0014 * tan(acos(clamp(ndl, 0.05, 1.0))), 0.00055, 0.0042);
    float sum = 0.0;
    for (int i = 0; i < 9; i++) {
      sum += texture(uShadowMap, vec3(proj.xy + poisson[i] * uShadowRadius, proj.z - bias));
    }
    return mix(1.0, sum / 9.0, edgeFade);
  }

  void main() {
    vec3 sun = normalize(uSunDir);
    vec3 V = normalize(uEyePos - vWorldPos);
    float dist = length(uEyePos - vWorldPos);
    vec3 fogHdr = evalSkyRadiance(normalize(vec3(-V.xy, max(0.03, -V.z * 0.2))), sun);
    float fogFactor = clamp(1.0 - exp(-pow(dist * 0.00088, 1.6)), 0.0, 0.78);

    // Mat 6: Soft Ambient Contact Shadow Blob under Drone
    if (vMatId > 5.5) {
      float r = clamp(vColor.r, 0.0, 1.0);
      float soft = pow(1.0 - r, 2.2) * vColor.a * uGlobalAlpha;
      fragColor = vec4(0.02, 0.03, 0.05, soft);
      return;
    }

    // Mat 5: Realistic Coastal Stucco/Limestone Facades with Sky-Reflective Glass & Sun Shadows
    if (vMatId > 4.5) {
      vec3 N = normalize(vNormal);
      if (!gl_FrontFacing) N = -N;
      vec2 tangent = normalize(vec2(-N.y, N.x));
      float along = dot(vWorldPos.xy, tangent);
      vec2 panel = vec2(fract(along / 3.0), fract(vWorldPos.z / 3.05));
      float window = step(0.23, panel.x) * step(panel.x, 0.74) * step(0.22, panel.y) * step(panel.y, 0.72) * step(2.0, vWorldPos.z);
      float frame = step(0.18, panel.x) * step(panel.x, 0.79) * step(0.17, panel.y) * step(panel.y, 0.77) * step(2.0, vWorldPos.z);
      float room = noise(vec2(floor(along / 3.0), floor(vWorldPos.z / 3.05)));

      // Stucco micro-normal bump
      float n1 = noise(vWorldPos.xy * 5.5 + vWorldPos.z * 5.5);
      float n2 = noise(vWorldPos.xy * 18.0 - vWorldPos.z * 14.0);
      vec3 stuccoN = normalize(N + vec3(tangent * ((n1 - 0.5) * 0.12), (n2 - 0.5) * 0.12) * (1.0 - window));

      vec3 albedoSrgb = vColor.rgb * (0.94 + 0.09 * fbm(vWorldPos.xy * 0.35 + vWorldPos.z * 0.25));
      vec3 plasterLin = pow(albedoSrgb, vec3(2.2));
      vec3 frameLin = pow(vec3(0.62, 0.61, 0.56), vec3(2.2));
      vec3 interiorLin = mix(vec3(0.015, 0.022, 0.032), vec3(0.08, 0.075, 0.06), room);

      float ledge = step(0.93, panel.y) * 0.18;
      float groundAO = mix(0.68, 1.0, smoothstep(0.0, 4.2, vWorldPos.z));
      float sillAO = (1.0 - ledge) * groundAO;

      float shadow = sampleSunShadow(N, sun);
      float diff = max(dot(stuccoN, sun), 0.0) * shadow;
      vec3 skyAmb = mix(vec3(0.08, 0.11, 0.16), vec3(0.18, 0.25, 0.36), stuccoN.z * 0.5 + 0.5);
      vec3 sunCol = vec3(1.65, 1.46, 1.18);

      vec3 wallHdr = mix(plasterLin, frameLin, frame) * sillAO * (skyAmb + sunCol * diff);

      // Architectural glass reflection + sun specular
      vec3 R = reflect(-V, N);
      float fresnel = 0.05 + 0.95 * pow(1.0 - max(dot(N, V), 0.0), 4.0);
      vec3 skyRefl = evalSkyRadiance(normalize(vec3(R.xy, max(R.z, 0.02))), sun) * (0.45 + 0.45 * shadow);
      vec3 H = normalize(sun + V);
      float glassSpec = pow(max(dot(N, H), 0.0), 180.0) * 2.2 * shadow;
      vec3 glassHdr = mix(interiorLin, skyRefl, clamp(fresnel * 1.15, 0.08, 0.92)) + sunCol * glassSpec;

      vec3 hdr = mix(wallHdr, glassHdr, window);
      hdr = mix(hdr, fogHdr, fogFactor);
      fragColor = vec4(linearToSrgb(acesToneMap(hdr)), vColor.a * uGlobalAlpha);
      return;
    }

    // Mat 4: Emissive trails, beacons, HUD markers
    if (vMatId > 3.5) {
      vec3 lin = pow(vColor.rgb, vec3(2.2)) * 1.45;
      vec3 hdr = mix(lin, fogHdr, fogFactor * 0.40);
      fragColor = vec4(linearToSrgb(acesToneMap(hdr)), vColor.a * uGlobalAlpha);
      return;
    }

    // Mat 3: Holographic Geofence Walls
    if (vMatId > 2.5) {
      float scan = 0.65 + 0.35 * sin(vWorldPos.z * 1.4 - uTime * 3.0);
      float vFade = clamp(1.0 - vWorldPos.z / 220.0, 0.18, 1.0);
      float gridX = step(0.94, fract(vWorldPos.x * 0.1)) + step(0.94, fract(vWorldPos.y * 0.1));
      float alpha = (vColor.a * scan * vFade + gridX * 0.008) * uGlobalAlpha;
      fragColor = vec4(vColor.rgb * (1.1 + gridX * 0.3), clamp(alpha, 0.008, 0.11));
      return;
    }

    // Mat 2: Water Surface with Shoreline Gradient, Normal Waves & Sun Glint
    if (vMatId > 1.5) {
      float depth = vColor.r;
      vec2 wp = vWorldPos.xy;
      float w1 = noise(wp * 0.24 + vec2(uTime * 0.52, uTime * 0.31));
      float w2 = noise(wp * 0.68 - vec2(uTime * 0.39, -uTime * 0.46));
      float w3 = noise(wp * 1.85 + vec2(-uTime * 0.78, uTime * 0.62));
      vec3 N = normalize(vec3((w1 - 0.5) * 0.22 + (w2 - 0.5) * 0.16, (w2 - 0.5) * 0.22 + (w3 - 0.5) * 0.14, 1.0));

      float fresnel = 0.03 + 0.97 * pow(1.0 - max(dot(N, V), 0.0), 4.5);
      vec3 shallowLin = pow(vec3(0.11, 0.44, 0.49), vec3(2.2));
      vec3 deepLin = pow(vec3(0.03, 0.15, 0.28), vec3(2.2));
      vec3 R = reflect(-V, N);
      vec3 skyRefl = evalSkyRadiance(normalize(vec3(R.xy, abs(R.z) + 0.04)), sun);

      vec3 waterHdr = mix(shallowLin, deepLin, clamp(depth / 12.0, 0.0, 1.0));
      waterHdr = mix(waterHdr * 0.85, skyRefl, clamp(fresnel * 0.92, 0.06, 0.90));

      vec3 H = normalize(sun + V);
      float spec = pow(max(dot(N, H), 0.0), 260.0) * 3.4 + pow(max(dot(N, H), 0.0), 28.0) * 0.22;
      waterHdr += vec3(1.65, 1.48, 1.20) * spec;

      float foamNoise = fbm(wp * 0.38 + vec2(uTime * 0.22, -uTime * 0.14));
      float shoreMask = clamp(1.0 - depth / 4.5, 0.0, 1.0);
      float foam = smoothstep(0.42, 0.82, shoreMask + foamNoise * 0.45 * shoreMask);
      waterHdr = mix(waterHdr, vec3(0.85, 0.90, 0.94), foam * 0.82);

      waterHdr = mix(waterHdr, fogHdr, fogFactor);
      float edgeAlpha = mix(0.94, 0.98, foam) * smoothstep(0.0, 0.35, depth + 0.25);
      fragColor = vec4(linearToSrgb(acesToneMap(waterHdr)), edgeAlpha * uGlobalAlpha);
      return;
    }

    // Mat 1: Ground, Coastal Promenade & Research Compound Concrete with Real-Time Sun Shadows
    if (vMatId > 0.5) {
      float fine = noise(vWorldPos.xy * 3.6);
      float macro = fbm(vWorldPos.xy * 0.08);
      float joint = max(step(0.986, fract(vWorldPos.x * 0.125)), step(0.986, fract(vWorldPos.y * 0.125)));
      vec3 N = normalize(vec3((fine - 0.5) * 0.08, (macro - 0.5) * 0.06, 1.0));

      vec3 albedoLin = pow(vColor.rgb * (0.93 + 0.09 * fine + 0.06 * macro) - joint * 0.025, vec3(2.2));
      float shadow = sampleSunShadow(vec3(0.0, 0.0, 1.0), sun);
      float diff = max(dot(N, sun), 0.0) * shadow;
      vec3 H = normalize(sun + V);
      float spec = pow(max(dot(N, H), 0.0), 32.0) * 0.08 * shadow;

      vec3 skyAmb = vec3(0.16, 0.21, 0.29);
      vec3 sunCol = vec3(1.62, 1.44, 1.16);
      vec3 hdr = albedoLin * (skyAmb + sunCol * diff) + sunCol * spec;
      hdr = mix(hdr, fogHdr, fogFactor);
      fragColor = vec4(linearToSrgb(acesToneMap(hdr)), 1.0);
      return;
    }

    // Mat 0: Standard Lit 3D Objects (Asphalt Roads, Rooftops, Palms, Helipad, Radar, Props)
    vec3 N = normalize(vNormal);
    if (!gl_FrontFacing) N = -N;
    float roadGrain = noise(vWorldPos.xy * 6.5);
    vec3 albedoLin = pow(vColor.rgb * (0.95 + 0.08 * roadGrain), vec3(2.2));

    float shadow = sampleSunShadow(N, sun);
    float diff = max(dot(N, sun), 0.0) * shadow;
    vec3 H = normalize(sun + V);
    float spec = pow(max(dot(N, H), 0.0), 48.0) * 0.18 * shadow;
    float rim = pow(1.0 - max(dot(N, V), 0.0), 3.5) * 0.06;

    vec3 amb = mix(vec3(0.09, 0.12, 0.17), vec3(0.19, 0.25, 0.34), N.z * 0.5 + 0.5);
    vec3 sunCol = vec3(1.62, 1.44, 1.16);
    vec3 hdr = albedoLin * (amb + sunCol * diff) + sunCol * spec + vec3(0.18, 0.24, 0.32) * rim;
    hdr = mix(hdr, fogHdr, fogFactor * 0.90);
    fragColor = vec4(linearToSrgb(acesToneMap(hdr)), vColor.a * uGlobalAlpha);
  }`;

  // ---------- Studio PBR Metallic-Roughness Shader for 47-Material NY I-95 Environment ----------
  const SCENE_PBR_VS = `#version 300 es
  precision highp float;
  layout(location = 0) in vec3 aPos;
  layout(location = 1) in vec3 aNormal;
  layout(location = 2) in vec4 aTangent;
  layout(location = 3) in vec2 aUV;

  uniform mat4 uViewProj;
  uniform mat4 uLightVP;

  out vec3 vWorldPos;
  out vec3 vNormal;
  out vec3 vTangent;
  out float vBitangentSign;
  out vec2 vUV;
  out vec4 vShadowCoord;

  void main() {
    vec4 wp = vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vNormal = normalize(aNormal);
    vTangent = normalize(aTangent.xyz);
    vBitangentSign = aTangent.w;
    vUV = aUV;
    vShadowCoord = uLightVP * wp;
    gl_Position = uViewProj * wp;
  }`;

  const SCENE_PBR_FS = `#version 300 es
  precision highp float;
  precision highp sampler2DShadow;

  in vec3 vWorldPos;
  in vec3 vNormal;
  in vec3 vTangent;
  in float vBitangentSign;
  in vec2 vUV;
  in vec4 vShadowCoord;

  uniform vec3 uEyePos;
  uniform vec3 uSunDir;
  uniform float uTime;
  uniform float uShadowRadius;

  uniform sampler2DShadow uShadowMap;
  uniform sampler2D uTexBase;
  uniform sampler2D uTexMR;
  uniform sampler2D uTexNormal;

  uniform int uHasBaseTex;
  uniform int uHasMRTex;
  uniform int uHasNormalTex;
  uniform int uRenderPass; // 0=opaque, 1=cutout, 2=decal, 3=water

  uniform vec4 uBaseColorFactor;
  uniform bool uRefineryFinish;
  uniform vec2 uMetallicRoughness;
  uniform float uAlphaCutoff;
  uniform vec2 uNmScale;
  uniform vec2 uNmOff;
  uniform float uNmRot;

  out vec4 fragColor;
  ${GLSL_COMMON}

  const float PI = 3.14159265359;
  const vec2 poisson9[9] = vec2[9](
    vec2(0.0, 0.0),
    vec2(-0.70, -0.45), vec2(0.72, -0.38),
    vec2(-0.35, 0.76),  vec2(0.48, 0.68),
    vec2(-0.88, 0.22),  vec2(0.86, 0.18),
    vec2(-0.14, -0.88), vec2(0.19, -0.84)
  );

  float hash2(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
  float noise2(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash2(i), hash2(i + vec2(1.0, 0.0)), u.x),
               mix(hash2(i + vec2(0.0, 1.0)), hash2(i + vec2(1.0, 1.0)), u.x), u.y);
  }

  float sampleSceneShadow(vec3 N, vec3 sun) {
    vec3 proj = vShadowCoord.xyz / max(vShadowCoord.w, 1e-5) * 0.5 + 0.5;
    if (proj.x <= 0.01 || proj.x >= 0.99 || proj.y <= 0.01 || proj.y >= 0.99 || proj.z <= 0.002 || proj.z >= 0.998) {
      return 1.0;
    }
    float edgeFade = smoothstep(0.01, 0.09, min(min(proj.x, 1.0 - proj.x), min(proj.y, 1.0 - proj.y)));
    float ndl = max(dot(N, sun), 0.0);
    float bias = clamp(0.0011 * tan(acos(clamp(ndl, 0.08, 1.0))), 0.00045, 0.0036);
    float sum = 0.0;
    for (int i = 0; i < 9; i++) {
      sum += texture(uShadowMap, vec3(proj.xy + poisson9[i] * uShadowRadius, proj.z - bias));
    }
    return mix(1.0, sum / 9.0, edgeFade);
  }

  void main() {
    vec4 bcSample = uHasBaseTex == 1 ? texture(uTexBase, vUV) : vec4(1.0);
    float alpha = bcSample.a * uBaseColorFactor.a;
    if (uRenderPass == 1 && alpha < uAlphaCutoff) {
      discard;
    }
    if (uRenderPass == 2 && alpha < 0.025) {
      discard;
    }

    vec3 sun = normalize(uSunDir);
    vec3 V = normalize(uEyePos - vWorldPos);
    float dist = length(uEyePos - vWorldPos);
    vec3 fogHdr = evalSkyRadiance(normalize(vec3(-V.xy, max(0.03, -V.z * 0.18))), sun);
    float fogFactor = clamp(1.0 - exp(-pow(dist * 0.00038, 1.55)), 0.0, 0.76);

    vec3 Ng = normalize(vNormal);
    if (!gl_FrontFacing) Ng = -Ng;

    // Animated Hudson / Harlem River PBR Water
    if (uRenderPass == 3) {
      vec2 wp = vWorldPos.xy;
      float w1 = noise2(wp * 0.14 + vec2(uTime * 0.36, uTime * 0.22));
      float w2 = noise2(wp * 0.42 - vec2(uTime * 0.28, -uTime * 0.31));
      vec3 N = normalize(vec3((w1 - 0.5) * 0.20 + (w2 - 0.5) * 0.14, (w2 - 0.5) * 0.20, 1.0));
      if (uHasNormalTex == 1) {
        float cr = cos(uNmRot), sr = sin(uNmRot);
        vec2 ruv = vec2(cr * vUV.x - sr * vUV.y, sr * vUV.x + cr * vUV.y) * uNmScale + uNmOff + vec2(uTime * 0.015, -uTime * 0.011);
        vec3 nTex = texture(uTexNormal, ruv).xyz * 2.0 - 1.0;
        N = normalize(N + vec3(nTex.xy * 0.22, 0.0));
      }
      float fresnel = 0.035 + 0.965 * pow(1.0 - max(dot(N, V), 0.0), 4.5);
      vec3 riverDeep = vec3(0.018, 0.068, 0.105);
      vec3 R = reflect(-V, N);
      vec3 skyRefl = evalSkyRadiance(normalize(vec3(R.xy, abs(R.z) + 0.04)), sun);
      vec3 H = normalize(sun + V);
      float spec = pow(max(dot(N, H), 0.0), 240.0) * 3.0 + pow(max(dot(N, H), 0.0), 26.0) * 0.18;
      vec3 wHdr = mix(riverDeep, skyRefl, clamp(fresnel * 0.90, 0.08, 0.88)) + vec3(1.65, 1.48, 1.20) * spec;
      wHdr = mix(wHdr, fogHdr, fogFactor);
      fragColor = vec4(linearToSrgb(acesToneMap(wHdr)), 1.0);
      return;
    }

    vec3 baseLin = pow(max(bcSample.rgb, vec3(0.0)), vec3(2.2)) * pow(max(uBaseColorFactor.rgb, vec3(0.0)), vec3(2.2));
    if (uRefineryFinish) {
      // Weathering in world metres keeps streaks continuous across pipe joints.
      vec2 surface = vec2(vWorldPos.x + 0.61*vWorldPos.y, vWorldPos.z);
      float streak = noise2(surface*vec2(2.6,0.26));
      float mottling = noise2((vWorldPos.xy+vWorldPos.z*0.33)*1.4);
      float patina = smoothstep(0.50,0.87,streak)*0.23*(1.0-abs(Ng.z));
      baseLin = mix(baseLin, baseLin*vec3(0.67,0.49,0.35), patina);
      baseLin *= 0.72 + 0.27*mottling + 0.10*smoothstep(45.0,52.0,vWorldPos.z);
    }
    vec4 mrSample = uHasMRTex == 1 ? texture(uTexMR, vUV) : vec4(1.0);
    float metallic = clamp((uHasMRTex == 1 ? mrSample.b : 1.0) * uMetallicRoughness.x, 0.0, 1.0);
    float roughness = clamp((uHasMRTex == 1 ? mrSample.g : 1.0) * uMetallicRoughness.y, 0.065, 0.98);

    vec3 N = Ng;
    if (uHasNormalTex == 1) {
      float cr = cos(uNmRot), sr = sin(uNmRot);
      vec2 ruv = vec2(cr * vUV.x - sr * vUV.y, sr * vUV.x + cr * vUV.y) * uNmScale + uNmOff;
      vec3 nTex = texture(uTexNormal, ruv).xyz * 2.0 - 1.0;
      vec3 T = normalize(vTangent - Ng * dot(Ng, vTangent));
      vec3 B = cross(Ng, T) * vBitangentSign;
      N = normalize(T * nTex.x + B * nTex.y + Ng * max(0.22, nTex.z));
    }

    // Foliage & grass subtle subsurface warmth so trees look lush in sunlight
    bool isFoliage = (uRenderPass == 1 && uAlphaCutoff > 0.2);
    vec3 F0 = mix(vec3(0.04), baseLin, metallic);
    vec3 H = normalize(V + sun);
    float NdotV = max(dot(N, V), 1e-4);
    float NdotL = max(dot(N, sun), 0.0);
    float NdotH = max(dot(N, H), 0.0);
    float VdotH = max(dot(V, H), 0.0);

    float a = roughness * roughness;
    float a2 = a * a;
    float denom = (NdotH * NdotH * (a2 - 1.0) + 1.0);
    float D = a2 / max(PI * denom * denom, 1e-6);

    float k = ((roughness + 1.0) * (roughness + 1.0)) / 8.0;
    float G = (NdotV / (NdotV * (1.0 - k) + k)) * (NdotL / (NdotL * (1.0 - k) + k));
    vec3 F = F0 + (1.0 - F0) * pow(1.0 - VdotH, 5.0);
    vec3 specBrdf = (D * G * F) / max(4.0 * NdotV * NdotL, 1e-4);
    vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);

    float shadow = sampleSceneShadow(Ng, sun);
    vec3 sunRadiance = vec3(2.25, 2.02, 1.68) * shadow;
    vec3 directHdr = (kD * baseLin / PI + specBrdf) * NdotL * sunRadiance;
    if (isFoliage) {
      float backLight = max(dot(-Ng, sun), 0.0) * shadow;
      directHdr += baseLin * vec3(0.55, 0.62, 0.28) * backLight * 0.45;
    }

    // Analytic Sky / Canyon Bounce Irradiance + Roughness-Filtered Sky IBL
    vec3 skyIrr = mix(vec3(0.16, 0.17, 0.19), vec3(0.30, 0.41, 0.58), N.z * 0.5 + 0.5);
    vec3 ambDiffuse = kD * baseLin * skyIrr;

    vec3 R = reflect(-V, N);
    vec3 envSky = evalSkyRadiance(normalize(mix(R, vec3(0.0, 0.0, 1.0), roughness * 0.65)), sun);
    vec3 F_ibl = F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(1.0 - NdotV, 5.0);
    vec3 ambSpec = envSky * F_ibl * mix(0.95, 0.16, roughness) * (0.45 + 0.55 * shadow);

    vec3 hdr = ambDiffuse + ambSpec + directHdr;
    hdr = mix(hdr, fogHdr, fogFactor);
    float outAlpha = uRenderPass == 2 ? alpha : 1.0;
    fragColor = vec4(linearToSrgb(acesToneMap(hdr)), outAlpha);
  }`;

  // ---------- Studio PBR Shader for the 83,712-Triangle Quadrotor ----------
  const DRONE_VS = `#version 300 es
  precision highp float;
  layout(location = 0) in vec3 aPos;
  layout(location = 1) in vec3 aNormal;
  layout(location = 2) in vec4 aTangent;
  layout(location = 3) in vec2 aUV;

  uniform mat4 uViewProj;
  uniform mat4 uModel;
  uniform mat4 uLightVP;

  out vec3 vWorldPos;
  out vec3 vNormal;
  out vec3 vTangent;
  out float vBitangentSign;
  out vec2 vUV;
  out vec4 vShadowCoord;

  void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    mat3 m3 = mat3(uModel);
    vWorldPos = wp.xyz;
    vNormal = normalize(m3 * aNormal);
    vTangent = normalize(m3 * aTangent.xyz);
    vBitangentSign = aTangent.w;
    vUV = aUV;
    vShadowCoord = uLightVP * wp;
    gl_Position = uViewProj * wp;
  }`;

  const DRONE_FS = `#version 300 es
  precision highp float;
  precision highp sampler2DShadow;

  in vec3 vWorldPos;
  in vec3 vNormal;
  in vec3 vTangent;
  in float vBitangentSign;
  in vec2 vUV;
  in vec4 vShadowCoord;

  uniform vec3 uEyePos;
  uniform vec3 uSunDir;
  uniform int uGhostMode;
  uniform sampler2D uTexDiffuse;
  uniform sampler2D uTexSpecGloss;
  uniform sampler2D uTexNormal;
  uniform sampler2D uTexAO;
  uniform sampler2DShadow uShadowMap;
  uniform float uShadowRadius;

  out vec4 fragColor;
  ${GLSL_COMMON}

  const float PI = 3.14159265359;

  float sampleDroneShadow(vec3 N, vec3 sun) {
    vec3 proj = vShadowCoord.xyz / max(vShadowCoord.w, 1e-5) * 0.5 + 0.5;
    if (proj.x <= 0.01 || proj.x >= 0.99 || proj.y <= 0.01 || proj.y >= 0.99 || proj.z >= 0.998) return 1.0;
    float bias = 0.0008;
    float s = 0.0;
    s += texture(uShadowMap, vec3(proj.xy + vec2(-0.5, -0.5) * uShadowRadius, proj.z - bias));
    s += texture(uShadowMap, vec3(proj.xy + vec2( 0.5, -0.5) * uShadowRadius, proj.z - bias));
    s += texture(uShadowMap, vec3(proj.xy + vec2(-0.5,  0.5) * uShadowRadius, proj.z - bias));
    s += texture(uShadowMap, vec3(proj.xy + vec2( 0.5,  0.5) * uShadowRadius, proj.z - bias));
    return s * 0.25;
  }

  void main() {
    vec3 V = normalize(uEyePos - vWorldPos);
    vec3 sun = normalize(uSunDir);
    vec3 Ng = normalize(vNormal);
    if (!gl_FrontFacing) Ng = -Ng;

    // Holographic Spoofed Ghost Mode (p_reported divergence visualization)
    if (uGhostMode == 1) {
      float fres = pow(1.0 - max(dot(Ng, V), 0.0), 2.2);
      vec3 ghostHdr = mix(vec3(0.95, 0.16, 0.12), vec3(1.8, 0.55, 0.35), fres);
      fragColor = vec4(linearToSrgb(acesToneMap(ghostHdr)), clamp(0.24 + fres * 0.52, 0.22, 0.72));
      return;
    }

    // Sample 2048x2048 PBR Atlases
    vec4 diffSample = texture(uTexDiffuse, vUV);
    vec4 sgSample = texture(uTexSpecGloss, vUV);
    vec3 nSample = texture(uTexNormal, vUV).xyz * 2.0 - 1.0;
    float ao = mix(0.28, 1.0, texture(uTexAO, vUV).r);

    vec3 diffuseAlbedo = pow(diffSample.rgb, vec3(2.2));
    vec3 F0 = clamp(pow(sgSample.rgb, vec3(2.2)), vec3(0.035), vec3(0.96));
    float gloss = sgSample.a;
    float roughness = clamp(1.0 - gloss, 0.055, 0.96);

    // Tangent-space normal mapping
    vec3 T = normalize(vTangent - Ng * dot(Ng, vTangent));
    vec3 B = cross(Ng, T) * vBitangentSign;
    vec3 N = normalize(T * nSample.x + B * nSample.y + Ng * max(0.2, nSample.z));

    // Cook-Torrance GGX Direct Sun BRDF
    vec3 L = sun;
    vec3 H = normalize(V + L);
    float NdotV = max(dot(N, V), 1e-4);
    float NdotL = max(dot(N, L), 0.0);
    float NdotH = max(dot(N, H), 0.0);
    float VdotH = max(dot(V, H), 0.0);

    float a = roughness * roughness;
    float a2 = a * a;
    float denom = (NdotH * NdotH * (a2 - 1.0) + 1.0);
    float D = a2 / max(PI * denom * denom, 1e-6);

    float k = ((roughness + 1.0) * (roughness + 1.0)) / 8.0;
    float Gv = NdotV / (NdotV * (1.0 - k) + k);
    float Gl = NdotL / (NdotL * (1.0 - k) + k);
    float G = Gv * Gl;

    vec3 F = F0 + (1.0 - F0) * pow(1.0 - VdotH, 5.0);
    vec3 specular = (D * G * F) / max(4.0 * NdotV * NdotL, 1e-4);

    float maxF0 = max(F0.r, max(F0.g, F0.b));
    vec3 kD = (1.0 - F) * clamp(1.0 - maxF0, 0.0, 1.0);
    vec3 directBrdf = (kD * diffuseAlbedo / PI + specular) * NdotL;

    float shadow = sampleDroneShadow(Ng, sun);
    vec3 sunRadiance = vec3(2.35, 2.12, 1.78) * shadow;

    // Analytic Sky / Ground Hemisphere Diffuse + Roughness-Filtered Specular IBL
    vec3 skyIrr = mix(vec3(0.20, 0.21, 0.19), vec3(0.32, 0.44, 0.62), N.z * 0.5 + 0.5);
    vec3 ambientDiffuse = kD * diffuseAlbedo * skyIrr * ao;

    vec3 R = reflect(-V, N);
    vec3 envSky = evalSkyRadiance(normalize(mix(R, vec3(0.0, 0.0, 1.0), roughness * 0.55)), sun);
    vec3 F_ibl = F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(1.0 - NdotV, 5.0);
    vec3 ambientSpec = envSky * F_ibl * mix(1.0, 0.32, roughness) * (0.45 + 0.55 * ao);

    vec3 hdr = ambientDiffuse + ambientSpec + directBrdf * sunRadiance;

    float dist = length(uEyePos - vWorldPos);
    float fogFactor = clamp(1.0 - exp(-pow(dist * 0.00088, 1.6)), 0.0, 0.72);
    vec3 fogHdr = evalSkyRadiance(normalize(vec3(-V.xy, max(0.03, -V.z * 0.2))), sun);
    hdr = mix(hdr, fogHdr, fogFactor);

    fragColor = vec4(linearToSrgb(acesToneMap(hdr)), 1.0);
  }`;

  // ---------- Main WebGL 2.0 Viewport Class ----------
  class Viewport3D {
    constructor(canvas, onAddWaypoint, onCameraModeChange = null) {
      this.canvas = canvas;
      this.onAddWaypoint = onAddWaypoint;
      this.onCameraModeChange = onCameraModeChange;
      this.gl = canvas.getContext("webgl2", { antialias: true, alpha: false });
      this.cameraMode = "chase"; // chase | inspect | free | orbit | fpv | top
      this.showGeofence = false;
      this.showGhost = false;
      this.showDiagnostics = false;
      this.wpPlaceMode = false;

      // Orbit / Chase / Free camera parameters
      this.worldId = "ny_i95";
      this.yaw = -2.72;
      this.pitch = 0.30;
      this.dist = 118;
      this.chaseDist = 1.95; // Close studio framing for the 83,712-triangle PBR quadrotor
      this.inspectDist = 1.08; // Ultra-close hero framing centered on the PBR quadrotor
      this.target = { x: -245, y: -625, z: 53 };
      this.freeEye = { x: -145, y: -108, z: 34 };
      this.freeYaw = 0.62;
      this.freePitch = -0.18;

      // Pre-start launch preview state
      this._startPreview = null;
      this._preStartTarget = this._defaultOverviewTarget("ny_i95");
      this._preStartCamInit = false;
      this._preStartUserMoved = false;
      this._lastBackendStartKey = "";
      this._lastSessionStarted = undefined;
      this._lastStartPinKey = "";
      this._surfaceHeightCache = new Map();

      // Smooth third-person game chase camera & 60 FPS dead-reckoned drone pose
      this._chaseYawRad = null;
      this._chasePitchRad = 0.26;
      this._smoothCamDist = null;
      this._manualLookTimer = 0.0;
      this._smoothRef = null;
      this._smoothRep = null;
      this._smoothAtt = null;
      this._smoothVel = { x: 0, y: 0, z: 0 };
      this._snapTimeS = -1;
      this._snapPerfMs = 0;
      this._snapYawDeg = undefined;
      this._estYawRateDps = 0.0;
      this.mouseSteerEnabled = false;
      this._pendingMouseDeltaX = 0.0;
      this._lastTrailKey = "";
      this._lastSpoofKey = "";
      this._lastDosKey = "";
      this._lastReplayKey = "";
      this._lastUnauthKey = "";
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
      this._renderScale = 1;
      this._frameTimeSum = 0;
      this._frameTimeCount = 0;
      this.pbrDrone = null;
      this.nyScene = null;
      this._nyLoading = false;
      this.nyWorldData = null;

      if (this.gl) {
        this._initGL();
      }
      this._bindEvents();
      this._startRenderLoop();
    }

    _defaultOverviewTarget(worldId) {
      if (worldId === "ny_i95") {
        return { target: { x: -256, y: -627, z: 53 }, dist: 153, pitch: 0.62, yaw: -1.06 };
      }
      return { target: { x: 0, y: 0, z: 12 }, dist: 240.0, pitch: 0.52, yaw: -2.2 };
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

    _initShadowMap() {
      const gl = this.gl;
      this.shadowSize = 2048;
      this.shadowTex = gl.createTexture();
      gl.bindTexture(gl.TEXTURE_2D, this.shadowTex);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.DEPTH_COMPONENT24, this.shadowSize, this.shadowSize, 0, gl.DEPTH_COMPONENT, gl.UNSIGNED_INT, null);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_COMPARE_MODE, gl.COMPARE_REF_TO_TEXTURE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_COMPARE_FUNC, gl.LEQUAL);

      this.shadowFbo = gl.createFramebuffer();
      gl.bindFramebuffer(gl.FRAMEBUFFER, this.shadowFbo);
      gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.TEXTURE_2D, this.shadowTex, 0);
      gl.drawBuffers([gl.NONE]);
      gl.readBuffer(gl.NONE);
      gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      gl.bindTexture(gl.TEXTURE_2D, null);
    }

    _initGL() {
      const gl = this.gl;
      this._anisoExt = gl.getExtension("EXT_texture_filter_anisotropic");

      // 1x1 white fallback texture so unused sampler2D slots never collide with sampler2DShadow on unit 0
      this._whiteTex = gl.createTexture();
      gl.bindTexture(gl.TEXTURE_2D, this._whiteTex);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, 1, 1, 0, gl.RGBA, gl.UNSIGNED_BYTE, new Uint8Array([255, 255, 255, 255]));
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
      gl.bindTexture(gl.TEXTURE_2D, null);

      this.shadowProg = this._link(SHADOW_VS, SHADOW_FS);
      this.shadowLocs = {
        uLightVP: gl.getUniformLocation(this.shadowProg, "uLightVP"),
        uModel: gl.getUniformLocation(this.shadowProg, "uModel"),
        uUseAlphaCut: gl.getUniformLocation(this.shadowProg, "uUseAlphaCut"),
        uTexBase: gl.getUniformLocation(this.shadowProg, "uTexBase"),
      };
      this._initShadowMap();

      this.scenePbrProg = this._link(SCENE_PBR_VS, SCENE_PBR_FS);
      this.scenePbrLocs = {
        uViewProj: gl.getUniformLocation(this.scenePbrProg, "uViewProj"),
        uLightVP: gl.getUniformLocation(this.scenePbrProg, "uLightVP"),
        uEyePos: gl.getUniformLocation(this.scenePbrProg, "uEyePos"),
        uSunDir: gl.getUniformLocation(this.scenePbrProg, "uSunDir"),
        uTime: gl.getUniformLocation(this.scenePbrProg, "uTime"),
        uShadowRadius: gl.getUniformLocation(this.scenePbrProg, "uShadowRadius"),
        uShadowMap: gl.getUniformLocation(this.scenePbrProg, "uShadowMap"),
        uTexBase: gl.getUniformLocation(this.scenePbrProg, "uTexBase"),
        uTexMR: gl.getUniformLocation(this.scenePbrProg, "uTexMR"),
        uTexNormal: gl.getUniformLocation(this.scenePbrProg, "uTexNormal"),
        uHasBaseTex: gl.getUniformLocation(this.scenePbrProg, "uHasBaseTex"),
        uHasMRTex: gl.getUniformLocation(this.scenePbrProg, "uHasMRTex"),
        uHasNormalTex: gl.getUniformLocation(this.scenePbrProg, "uHasNormalTex"),
        uRenderPass: gl.getUniformLocation(this.scenePbrProg, "uRenderPass"),
        uRefineryFinish: gl.getUniformLocation(this.scenePbrProg, "uRefineryFinish"),
        uBaseColorFactor: gl.getUniformLocation(this.scenePbrProg, "uBaseColorFactor"),
        uMetallicRoughness: gl.getUniformLocation(this.scenePbrProg, "uMetallicRoughness"),
        uAlphaCutoff: gl.getUniformLocation(this.scenePbrProg, "uAlphaCutoff"),
        uNmScale: gl.getUniformLocation(this.scenePbrProg, "uNmScale"),
        uNmOff: gl.getUniformLocation(this.scenePbrProg, "uNmOff"),
        uNmRot: gl.getUniformLocation(this.scenePbrProg, "uNmRot"),
      };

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
        uLightVP: gl.getUniformLocation(this.worldProg, "uLightVP"),
        uEyePos: gl.getUniformLocation(this.worldProg, "uEyePos"),
        uSunDir: gl.getUniformLocation(this.worldProg, "uSunDir"),
        uTime: gl.getUniformLocation(this.worldProg, "uTime"),
        uGlobalAlpha: gl.getUniformLocation(this.worldProg, "uGlobalAlpha"),
        uShadowMap: gl.getUniformLocation(this.worldProg, "uShadowMap"),
        uShadowRadius: gl.getUniformLocation(this.worldProg, "uShadowRadius"),
      };

      this.droneProg = this._link(DRONE_VS, DRONE_FS);
      this.droneLocs = {
        uViewProj: gl.getUniformLocation(this.droneProg, "uViewProj"),
        uModel: gl.getUniformLocation(this.droneProg, "uModel"),
        uLightVP: gl.getUniformLocation(this.droneProg, "uLightVP"),
        uEyePos: gl.getUniformLocation(this.droneProg, "uEyePos"),
        uSunDir: gl.getUniformLocation(this.droneProg, "uSunDir"),
        uGhostMode: gl.getUniformLocation(this.droneProg, "uGhostMode"),
        uTexDiffuse: gl.getUniformLocation(this.droneProg, "uTexDiffuse"),
        uTexSpecGloss: gl.getUniformLocation(this.droneProg, "uTexSpecGloss"),
        uTexNormal: gl.getUniformLocation(this.droneProg, "uTexNormal"),
        uTexAO: gl.getUniformLocation(this.droneProg, "uTexAO"),
        uShadowMap: gl.getUniformLocation(this.droneProg, "uShadowMap"),
        uShadowRadius: gl.getUniformLocation(this.droneProg, "uShadowRadius"),
      };

      this._buildTerrainAndWater();
      this._buildStreetLandscape();
      this._buildFallbackDroneAndBlurDiscs();
      this._loadNyI95Scene();
      this._loadStudioDronePBR();
      this.dynTrail = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
      this.dynSpoofBeam = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
      this.dynDosEffect = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
      this.dynReplayEffect = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
      this.dynUnauthEffect = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
      this.dynWaypoints = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
      this.dynStartPin = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
      this.dynStartPinOpaque = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
    }

    _disposeMesh(mesh) {
      if (!mesh) return;
      this.gl.deleteBuffer(mesh.vbo);
      this.gl.deleteVertexArray(mesh.vao);
    }

    _loadImageTexture(url) {
      const gl = this.gl;
      return new Promise((resolve, reject) => {
        const img = new Image();
        img.onload = () => {
          const tex = gl.createTexture();
          gl.bindTexture(gl.TEXTURE_2D, tex);
          gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, false);
          gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, img);
          gl.generateMipmap(gl.TEXTURE_2D);
          gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
          gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
          gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.REPEAT);
          gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.REPEAT);
          if (this._anisoExt) {
            const maxAniso = gl.getParameter(this._anisoExt.MAX_TEXTURE_MAX_ANISOTROPY_EXT);
            gl.texParameterf(gl.TEXTURE_2D, this._anisoExt.TEXTURE_MAX_ANISOTROPY_EXT, Math.min(8, maxAniso));
          }
          gl.bindTexture(gl.TEXTURE_2D, null);
          resolve(tex);
        };
        img.onerror = () => reject(new Error(`Failed loading texture ${url}`));
        img.src = url;
      });
    }

    async _loadStudioDronePBR() {
      const gl = this.gl;
      if (!gl) return;
      try {
        const [binResp, texDiff, texSG, texNorm, texAO] = await Promise.all([
          fetch("/assets/drone_pbr.bin"),
          this._loadImageTexture("/assets/drone_diffuse.png"),
          this._loadImageTexture("/assets/drone_specgloss.png"),
          this._loadImageTexture("/assets/drone_normal.png"),
          this._loadImageTexture("/assets/drone_ao.png"),
        ]);
        if (!binResp.ok) throw new Error("drone_pbr.bin unavailable");
        const buf = await binResp.arrayBuffer();
        const dv = new DataView(buf);
        const magic = String.fromCharCode(
          dv.getUint8(0), dv.getUint8(1), dv.getUint8(2), dv.getUint8(3),
          dv.getUint8(4), dv.getUint8(5), dv.getUint8(6), dv.getUint8(7)
        );
        if (magic !== "DRNPBR01") throw new Error("Unexpected drone_pbr.bin header");

        const numGroups = dv.getUint32(8, true);
        const totalVerts = dv.getUint32(12, true);
        const totalIndices = dv.getUint32(16, true);
        const strideFloats = dv.getUint32(20, true);

        const hubs = [];
        for (let i = 0; i < 4; i++) {
          const base = 24 + i * 12;
          hubs.push([dv.getFloat32(base, true), dv.getFloat32(base + 4, true), dv.getFloat32(base + 8, true)]);
        }

        const groups = [];
        for (let g = 0; g < numGroups; g++) {
          const base = 72 + g * 8;
          groups.push({
            firstIndex: dv.getUint32(base, true),
            count: dv.getUint32(base + 4, true),
          });
        }

        const vertBytes = totalVerts * strideFloats * 4;
        const vertArray = new Float32Array(buf, 112, totalVerts * strideFloats);
        const idxArray = new Uint32Array(buf, 112 + vertBytes, totalIndices);

        const vao = gl.createVertexArray();
        const vbo = gl.createBuffer();
        const ebo = gl.createBuffer();
        gl.bindVertexArray(vao);
        gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
        gl.bufferData(gl.ARRAY_BUFFER, vertArray, gl.STATIC_DRAW);
        gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ebo);
        gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, idxArray, gl.STATIC_DRAW);

        const stride = 12 * 4;
        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(0, 3, gl.FLOAT, false, stride, 0);
        gl.enableVertexAttribArray(1);
        gl.vertexAttribPointer(1, 3, gl.FLOAT, false, stride, 12);
        gl.enableVertexAttribArray(2);
        gl.vertexAttribPointer(2, 4, gl.FLOAT, false, stride, 24);
        gl.enableVertexAttribArray(3);
        gl.vertexAttribPointer(3, 2, gl.FLOAT, false, stride, 40);
        gl.bindVertexArray(null);

        this.pbrDrone = { vao, vbo, ebo, hubs, groups, texDiff, texSG, texNorm, texAO };
        this.canvas.dataset.dronePbrReady = "true";
      } catch (err) {
        console.warn("Studio PBR drone fallback active:", err.message);
      }
    }

    async _decodeBlobTexture(bytes, mime) {
      const gl = this.gl;
      const blob = new Blob([bytes], { type: mime || "image/jpeg" });
      let source = null;
      if (typeof createImageBitmap === "function") {
        try {
          source = await createImageBitmap(blob, { imageOrientation: "none", premultiplyAlpha: "none" });
        } catch (_) {
          source = null;
        }
      }
      if (!source) {
        const objUrl = URL.createObjectURL(blob);
        try {
          source = await new Promise((resolve, reject) => {
            const img = new Image();
            img.onload = () => resolve(img);
            img.onerror = () => reject(new Error("Blob image decode failed"));
            img.src = objUrl;
          });
        } finally {
          URL.revokeObjectURL(objUrl);
        }
      }
      const tex = gl.createTexture();
      gl.bindTexture(gl.TEXTURE_2D, tex);
      gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, false);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, source);
      gl.generateMipmap(gl.TEXTURE_2D);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.REPEAT);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.REPEAT);
      if (this._anisoExt) {
        const maxAniso = gl.getParameter(this._anisoExt.MAX_TEXTURE_MAX_ANISOTROPY_EXT);
        gl.texParameterf(gl.TEXTURE_2D, this._anisoExt.TEXTURE_MAX_ANISOTROPY_EXT, Math.min(8, maxAniso));
      }
      gl.bindTexture(gl.TEXTURE_2D, null);
      if (source && typeof source.close === "function") {
        source.close();
      }
      return tex;
    }

    async _loadNyI95Scene() {
      const gl = this.gl;
      if (!gl || this.nyScene || this._nyLoading) return;
      this._nyLoading = true;
      try {
        const [binResp, worldResp] = await Promise.all([
          fetch("/assets/ny_i95_scene.bin"),
          fetch("/assets/ny-i95-world.json"),
        ]);
        if (!binResp.ok) throw new Error("ny_i95_scene.bin unavailable");
        if (worldResp.ok) {
          this.nyWorldData = await worldResp.json();
          if (this.worldId === "ny_i95") {
            this.world = WORLD_DATA = this.nyWorldData;
            ACTIVE_ORIGIN = NY_ORIGIN;
          }
        }
        const buf = await binResp.arrayBuffer();
        const dv = new DataView(buf);
        const magic = String.fromCharCode(
          dv.getUint8(0), dv.getUint8(1), dv.getUint8(2), dv.getUint8(3),
          dv.getUint8(4), dv.getUint8(5), dv.getUint8(6), dv.getUint8(7)
        );
        if (magic !== "NYI95P01") throw new Error("Unexpected ny_i95_scene.bin header");

        const jsonLen = dv.getUint32(8, true);
        const vertCount = dv.getUint32(12, true);
        const idxCount = dv.getUint32(16, true);
        const texBlobLen = dv.getUint32(20, true);

        const jsonStr = new TextDecoder("utf-8").decode(new Uint8Array(buf, 24, jsonLen));
        const manifest = JSON.parse(jsonStr);

        const vertOffset = 24 + jsonLen;
        const vertByteLen = vertCount * 12 * 4;
        const idxOffset = vertOffset + vertByteLen;
        const idxByteLen = idxCount * 4;
        const texOffset = idxOffset + idxByteLen;

        const vertArray = new Float32Array(buf, vertOffset, vertCount * 12);
        const idxArray = new Uint32Array(buf, idxOffset, idxCount);

        const vao = gl.createVertexArray();
        const vbo = gl.createBuffer();
        const ebo = gl.createBuffer();
        gl.bindVertexArray(vao);
        gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
        gl.bufferData(gl.ARRAY_BUFFER, vertArray, gl.STATIC_DRAW);
        gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ebo);
        gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, idxArray, gl.STATIC_DRAW);

        const stride = 12 * 4;
        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(0, 3, gl.FLOAT, false, stride, 0);
        gl.enableVertexAttribArray(1);
        gl.vertexAttribPointer(1, 3, gl.FLOAT, false, stride, 12);
        gl.enableVertexAttribArray(2);
        gl.vertexAttribPointer(2, 4, gl.FLOAT, false, stride, 24);
        gl.enableVertexAttribArray(3);
        gl.vertexAttribPointer(3, 2, gl.FLOAT, false, stride, 40);
        gl.bindVertexArray(null);

        const textures = await Promise.all(
          manifest.textures.map((tm) => {
            if (tm.offset + tm.length > texBlobLen) return Promise.resolve(this._whiteTex);
            const slice = new Uint8Array(buf, texOffset + tm.offset, tm.length);
            return this._decodeBlobTexture(slice, tm.mime);
          })
        );

        const batches = manifest.batches;
        const shadowBatches = [];
        for (const batch of batches.filter(b => b.castShadow)) {
          const prev = shadowBatches.at(-1);
          if (prev && prev.pass === 0 && batch.pass === 0 && prev.firstIndex+prev.count === batch.firstIndex && prev.bounds && batch.bounds) {
            prev.count += batch.count;
            prev.bounds = prev.bounds.map((value,i) => (i<3?Math.min:Math.max)(value,batch.bounds[i]));
          } else shadowBatches.push({...batch});
        }
        this.nyScene = {
          vertices: vertArray, indices: idxArray,
          vao,
          vbo,
          ebo,
          textures,
          batches,
          shadowBatches,
          opaqueBatches: batches.filter((b) => b.pass === 0),
          cutoutBatches: batches.filter((b) => b.pass === 1),
          decalBatches: batches.filter((b) => b.pass === 2),
          waterBatches: batches.filter((b) => b.pass === 3),
        };
        this.canvas.dataset.nySceneReady = "true";
        this.canvas.dataset.worldReady = "true";
        this.canvas.dataset.buildings = this.nyWorldData?.buildings?.length || 0;
        this._surfaceHeightCache.clear();
        if (this._startPreview) {
          this._lastStartPinKey = "";
          this._updateStartPinMesh(this._startPreview);
        }
        this.canvas.dispatchEvent(new CustomEvent("geographyready", { detail: this.nyWorldData }));
      } catch (err) {
        this.canvas.dataset.worldReady = "error";
        console.error("NY I-95 3D scene load error:", err.message);
      } finally {
        this._nyLoading = false;
      }
    }

    setWorld(worldId) {
      if (worldId !== "ny_i95") return;
      if (this.worldId === worldId) return;
      this.worldId = worldId;
      ACTIVE_ORIGIN = NY_ORIGIN;
      if (worldId === "ny_i95") {
        if (this.nyWorldData) this.world = WORLD_DATA = this.nyWorldData;
        if (!this.nyScene) this._loadNyI95Scene();
      }
      this._startPreview = null;
      this._preStartUserMoved = false;
      this._preStartCamInit = false;
      this._preStartTarget = this._defaultOverviewTarget(worldId);
      const ov = this._preStartTarget;
      this.target = { ...ov.target };
      this.dist = ov.dist;
      this.pitch = ov.pitch;
      this.yaw = ov.yaw;
      this._updateStartPinMesh(null);
    }

    _buildTerrainAndWater() {
      const terrain = new MeshBuilder(), water = new MeshBuilder();
      const coast = this.world?.coastline?.find((c) => c.length > 2 && c[0][0] > c.at(-1)[0]);
      if (coast) {
        const land = [...coast, [coast.at(-1)[0], -900], [coast[0][0], -900], coast[0]];
        addPolygon(terrain, land, 0, [0.70, 0.67, 0.59, 1], 1);
        for (const area of this.world.water) {
          for (const tri of polygonTriangles(area.polygon).triangles) {
            for (const p of tri) {
              const dShore = clamp(polylineDistance(p[0], p[1], coast) * 0.22 + 0.35, 0.35, 14.0);
              water.pushVert(p[0], p[1], WATER_LEVEL, 0, 0, 1, dShore, 0, 0, 0.96, 2.0);
            }
          }
        }
        // Masonry coastal seawall & promenade cap along extracted shoreline
        for (let i = 1; i < coast.length; i++) {
          addStrip(terrain, coast[i - 1], coast[i], 3.8, 0.20, [0.74, 0.71, 0.63, 1]);
          addStrip(terrain, coast[i - 1], coast[i], 1.2, 0.58, [0.86, 0.83, 0.75, 1]);
        }
      } else {
        terrain.addQuad([-900, -900, 0], [900, -900, 0], [900, 2300, 0], [-900, 2300, 0], [0.70, 0.67, 0.59, 1], 1);
      }
      // Research compound concrete apron + subtle perimeter safety stripe at 50 m
      terrain.addQuad([-59, -59, 0.015], [59, -59, 0.015], [59, 59, 0.015], [-59, 59, 0.015], [0.58, 0.60, 0.61, 1], 1);
      const curb = [0.78, 0.64, 0.26, 1];
      addStrip(terrain, [-50, -50], [50, -50], 0.35, 0.032, curb, 0);
      addStrip(terrain, [50, -50], [50, 50], 0.35, 0.032, curb, 0);
      addStrip(terrain, [50, 50], [-50, 50], 0.35, 0.032, curb, 0);
      addStrip(terrain, [-50, 50], [-50, -50], 0.35, 0.032, curb, 0);

      this._disposeMesh(this.terrainMesh);
      this._disposeMesh(this.waterMesh);
      this.terrainMesh = this._uploadMesh(terrain);
      this.waterMesh = this._uploadMesh(water);
    }

    _buildGeographicCity() {
      const city = new MeshBuilder(), roads = new MeshBuilder(), details = new MeshBuilder();
      const palette = [
        [0.79, 0.74, 0.64], [0.73, 0.71, 0.65], [0.85, 0.79, 0.67],
        [0.69, 0.73, 0.74], [0.79, 0.67, 0.56], [0.82, 0.80, 0.73],
      ];
      for (const area of this.world.landuse) {
        const green = ["grass", "park", "garden", "recreation_ground"].includes(area.kind);
        if (green) addPolygon(roads, area.polygon, 0.02, [0.34, 0.46, 0.29, 1]);
      }
      for (const road of this.world.roads) {
        const walk = ["footway", "pedestrian", "path", "steps", "cycleway"].includes(road.kind);
        for (let i = 1; i < road.points.length; i++) {
          const a = road.points[i - 1], b = road.points[i];
          addStrip(roads, a, b, road.width + 2.8, 0.03, [0.74, 0.72, 0.65, 1]);
          addStrip(roads, a, b, road.width, 0.045, walk ? [0.66, 0.63, 0.56, 1] : [0.22, 0.24, 0.26, 1]);
          const len = Math.hypot(b[0] - a[0], b[1] - a[1]);
          if (!walk && road.width >= 9 && len > 8) {
            const dx = (b[0] - a[0]) / len, dy = (b[1] - a[1]) / len;
            for (let d = 3; d < len - 2; d += 10) {
              addStrip(roads, [a[0] + dx * d, a[1] + dy * d], [a[0] + dx * Math.min(d + 3.8, len), a[1] + dy * Math.min(d + 3.8, len)], 0.16, 0.06, [0.92, 0.89, 0.74, 1]);
            }
          }
        }
      }
      for (const b of this.world.buildings) {
        const geo = polygonTriangles(b.polygon), h = b.height;
        const seed = Number(b.id) || 1, color = palette[seed % palette.length];
        const xs = geo.points.map((p) => p[0]), ys = geo.points.map((p) => p[1]);
        const xmin = Math.min(...xs), xmax = Math.max(...xs), ymin = Math.min(...ys), ymax = Math.max(...ys);
        for (let i = 0; i < geo.points.length; i++) {
          const a = geo.points[i], c = geo.points[(i + 1) % geo.points.length];
          city.addQuad([a[0], a[1], 0], [c[0], c[1], 0], [c[0], c[1], h], [a[0], a[1], h], [...color, 1], 5);
          addStrip(details, a, c, 0.28, h + 0.08, [0.85, 0.83, 0.77, 1]);
        }
        for (const tri of geo.triangles) city.addTri(...tri.map((p) => [p[0], p[1], h]), [0.54, 0.55, 0.52, 1]);
        const cx = (xmin + xmax) / 2, cy = (ymin + ymax) / 2;
        if (xmax - xmin > 8 && ymax - ymin > 8 && geo.triangles.length) {
          details.addBox(cx - 1.2, cx + 1.2, cy - 1.1, cy + 1.1, h - 0.8, h + 0.12, [0.71, 0.72, 0.69, 1]);
          if (seed % 3 === 0) details.addBox(cx + 1.8, cx + 4.8, cy - 1, cy + 1, h - 0.05, h + 0.1, [0.16, 0.24, 0.30, 1]);
        }
      }
      this._disposeMesh(this.cityMesh);
      this._disposeMesh(this.roadsMesh);
      this._disposeMesh(this.cityDetailMesh);
      this.cityMesh = this._uploadMesh(city);
      this.roadsMesh = this._uploadMesh(roads);
      this.cityDetailMesh = this._uploadMesh(details);
    }

    _buildStreetLandscape() {
      const trees = new MeshBuilder();
      const world = this.world;
      if (world) {
        let serial = 0;
        for (const road of world.roads) {
          if (road.width < 9) continue;
          for (let i = 1; i < road.points.length; i++) {
            const a = road.points[i - 1], b = road.points[i], length = Math.hypot(b[0] - a[0], b[1] - a[1]);
            const dx = (b[0] - a[0]) / (length || 1), dy = (b[1] - a[1]) / (length || 1);
            for (let d = 20; d < length; d += 65) {
              const side = serial++ % 2 ? 1 : -1;
              const x = a[0] + dx * d - dy * (road.width / 2 + 1) * side;
              const y = a[1] + dy * d + dx * (road.width / 2 + 1) * side;
              if (Math.abs(x) < 61 && Math.abs(y) < 61) continue;
              const h = 6 + (serial % 4) * 0.35;
              trees.addCylinder(x, y, 0, h, 0.19, 0.12, 8, [0.40, 0.32, 0.22, 1], 0, false);
              for (let f = 0; f < 8; f++) {
                const ang = (f * Math.PI * 2) / 8, xx = Math.cos(ang), yy = Math.sin(ang), px = -yy * 0.42, py = xx * 0.42;
                trees.addQuad([x, y, h + 0.35], [x + xx * 1.8 + px, y + yy * 1.8 + py, h + 0.1], [x + xx * 3.2, y + yy * 3.2, h - 0.9], [x + xx * 1.8 - px, y + yy * 1.8 - py, h + 0.1], [0.24, 0.38, 0.21, 1]);
              }
              if (serial % 2 === 0) {
                trees.addCylinder(x + 2, y, 0, 7, 0.055, 0.04, 6, [0.35, 0.39, 0.40, 1], 0, false);
                trees.addBox(x + 1.7, x + 2.6, y - 0.14, y + 0.14, 6.9, 7.05, [0.80, 0.82, 0.78, 1]);
              }
            }
          }
        }
      }
      this._disposeMesh(this.treeMesh);
      this.treeMesh = this._uploadMesh(trees);
    }

    _buildFallbackDroneAndBlurDiscs() {
      // Lightweight procedural fallback used only during the ~100ms before drone_pbr.bin finishes loading,
      // plus translucent high-RPM rotor motion-blur discs & soft ground contact shadow mesh!
      const body = new MeshBuilder();
      const ghost = new MeshBuilder();
      const buildInto = (mb, cBody, cCanopy, cOuter, alpha) => {
        mb.addCylinder(0, 0, -0.04, 0.05, 0.10, 0.08, 20, [...cBody, alpha], 0.0, true);
        mb.addBox(-0.18, 0.19, -0.07, 0.07, -0.03, 0.04, [...cCanopy, alpha], 0.0, true);
        for (const [hx, hy] of [[0.174, 0.205], [0.174, -0.205], [-0.174, -0.205], [-0.174, 0.205]]) {
          mb.addRingDuct(hx, hy, -0.02, 0.03, 0.09, 0.11, 20, [...cOuter, alpha], [...cBody, alpha], [...cCanopy, alpha]);
        }
      };
      buildInto(body, [0.22, 0.26, 0.30], [0.85, 0.89, 0.92], [0.74, 0.80, 0.84], 1.0);
      buildInto(ghost, [0.95, 0.28, 0.28], [1.0, 0.45, 0.45], [0.95, 0.25, 0.25], 0.42);
      this.droneFallbackMesh = this._uploadMesh(body);
      this.droneGhostFallbackMesh = this._uploadMesh(ghost);

      // Subtle motion-blur rotor disc (radius 0.102 m matching studio GLB 3-blade prop radius!)
      const makeBlurDisc = (col) => {
        const dm = new MeshBuilder();
        const segs = 28, r = 0.102;
        for (let i = 0; i < segs; i++) {
          const a0 = (i / segs) * Math.PI * 2, a1 = ((i + 1) / segs) * Math.PI * 2;
          dm.pushVert(0, 0, 0.002, 0, 0, 1, col[0], col[1], col[2], 0.05, 0.0);
          dm.pushVert(Math.cos(a0) * r, Math.sin(a0) * r, 0.002, 0, 0, 1, col[0], col[1], col[2], 0.16, 0.0);
          dm.pushVert(Math.cos(a1) * r, Math.sin(a1) * r, 0.002, 0, 0, 1, col[0], col[1], col[2], 0.16, 0.0);
        }
        return this._uploadMesh(dm);
      };
      this.propBlurMesh = makeBlurDisc([0.78, 0.82, 0.86]);

      // Soft ground contact shadow disc (Mat 6)
      const sm = new MeshBuilder();
      const segs = 28;
      for (let i = 0; i < segs; i++) {
        const a0 = (i / segs) * Math.PI * 2, a1 = ((i + 1) / segs) * Math.PI * 2;
        sm.pushVert(0, 0, 0, 0, 0, 1, 0.0, 0, 0, 0.42, 6.0);
        sm.pushVert(Math.cos(a0), Math.sin(a0), 0, 0, 0, 1, 1.0, 0, 0, 0.42, 6.0);
        sm.pushVert(Math.cos(a1), Math.sin(a1), 0, 0, 0, 1, 1.0, 0, 0, 0.42, 6.0);
      }
      this.contactShadowMesh = this._uploadMesh(sm);
    }

    _ensureSiteMeshes(site, safety) {
      const bSig = (site.buildings || []).map((b) => [b.name, b.x_min, b.x_max, b.y_min, b.y_max, b.height, b.kind]);
      const key = JSON.stringify([
        site.target_waypoint,
        site.protected_half_size,
        site.protected_max_alt,
        site.outer_half_size,
        safety ? safety.max_alt : null,
        bSig,
      ]);
      if (this._builtSiteKey === key) return;
      this._builtSiteKey = key;

      const bMesh = new MeshBuilder();
      // Research / industrial facility structures matching exact backend collision boxes
      this._radarPos = null;
      for (const b of site.buildings) {
        const cx = (b.x_min + b.x_max) / 2, cy = (b.y_min + b.y_max) / 2;
        const radius = (b.x_max - b.x_min) / 2;
        if (b.kind === "tower" || b.kind === "tank") {
          const shell = b.kind === "tower" ? [0.66, 0.63, 0.58, 1] : [0.69, 0.73, 0.75, 1];
          const profile = b.kind === "tower"
            ? [[0, 1], [0.12, 0.91], [0.38, 0.69], [0.7, 0.59], [1, 0.69]]
            : [[0, 1], [0.9, 1], [1, 0.8]];
          for (let i = 1; i < profile.length; i++) {
            const [low, r0] = profile[i - 1], [high, r1] = profile[i];
            bMesh.addCylinder(cx, cy, low * b.height, high * b.height, r0 * radius, r1 * radius, 40, shell, 0, true);
          }
          if (b.kind === "tower") {
            bMesh.addCylinder(cx, cy, b.height, b.height + 0.02, radius * 0.59, radius * 0.59, 40, [0.17, 0.19, 0.19, 1], 0, true);
          } else {
            for (const level of [0.14, 0.48, 0.84]) {
              bMesh.addCylinder(cx, cy, level*b.height, level*b.height+0.14, radius+0.03, radius+0.03, 40, [0.36,0.41,0.42,1], 0, false);
            }
          }
          continue;
        }
        bMesh.addBox(b.x_min, b.x_max, b.y_min, b.y_max, 0, b.height, [0.68, 0.72, 0.74, 1], 5);
        bMesh.addBox(b.x_min - 0.18, b.x_max + 0.18, b.y_min - 0.18, b.y_max + 0.18, b.height - 0.22, b.height, [0.34, 0.40, 0.44, 1]);
        for (let x = b.x_min + 2; x < b.x_max - 3; x += 4.6) {
          bMesh.addBox(x, x + 3.8, b.y_min + 2, b.y_max - 2, b.height - 0.04, b.height + 0.02, [0.12, 0.22, 0.32, 1]);
        }
        if (b.name && b.name.includes("Control")) {
          this._radarPos = { x: cx, y: cy, z: b.height - 3.0 };
          bMesh.addCylinder(cx, cy, b.height - 2.8, b.height - 0.2, 0.28, 0.22, 12, [0.52, 0.57, 0.60, 1], 0, true);
        }
      }
      this._disposeMesh(this.buildingsMesh);
      this.buildingsMesh = this._uploadMesh(bMesh);

      const rMesh = new MeshBuilder();
      rMesh.addBox(-2.4, 2.4, -0.35, 0.35, 0.0, 1.4, [0.85, 0.89, 0.92, 1], 0.0, true);
      rMesh.addBox(-0.3, 0.3, 0.0, 1.4, 0.5, 0.9, [0.30, 0.46, 0.54, 1], 0.0, true);
      this._disposeMesh(this.radarMesh);
      this.radarMesh = this._uploadMesh(rMesh);

      const gMesh = new MeshBuilder();
      const ph = site.protected_half_size;
      const pz = site.protected_max_alt;
      const [cx, cy] = site.target_waypoint;
      const base = this.nyWorldData?.training_site?.ground_z || 45;
      const wallCol = [0.86, 0.36, 0.28, 0.055];
      gMesh.addQuad([cx-ph, cy-ph, base], [cx+ph, cy-ph, base], [cx+ph, cy-ph, pz], [cx-ph, cy-ph, pz], wallCol, 3.0);
      gMesh.addQuad([cx+ph, cy+ph, base], [cx-ph, cy+ph, base], [cx-ph, cy+ph, pz], [cx+ph, cy+ph, pz], wallCol, 3.0);
      gMesh.addQuad([cx+ph, cy-ph, base], [cx+ph, cy+ph, base], [cx+ph, cy+ph, pz], [cx+ph, cy-ph, pz], wallCol, 3.0);
      gMesh.addQuad([cx-ph, cy+ph, base], [cx-ph, cy-ph, base], [cx-ph, cy-ph, pz], [cx-ph, cy+ph, pz], wallCol, 3.0);
      const edgeCol = [0.88, 0.42, 0.30, 0.36];
      for (const [dx, dy] of [[-ph, -ph], [ph, -ph], [ph, ph], [-ph, ph]]) {
        gMesh.addBox(cx + dx - 0.10, cx + dx + 0.10, cy + dy - 0.10, cy + dy + 0.10, base, pz, edgeCol, 4.0);
      }
      const oh = site.outer_half_size;
      const maxAlt = (safety && Number.isFinite(safety.max_alt)) ? safety.max_alt : 220.0;
      const cya = [0.28, 0.62, 0.74, 0.45];
      gMesh.addBox(-oh, oh, -oh - 0.4, -oh + 0.4, maxAlt - 0.5, maxAlt, cya, 4.0);
      gMesh.addBox(-oh, oh, oh - 0.4, oh + 0.4, maxAlt - 0.5, maxAlt, cya, 4.0);
      gMesh.addBox(-oh - 0.4, -oh + 0.4, -oh, oh, maxAlt - 0.5, maxAlt, cya, 4.0);
      gMesh.addBox(oh - 0.4, oh + 0.4, -oh, oh, maxAlt - 0.5, maxAlt, cya, 4.0);
      this._disposeMesh(this.geofenceMesh);
      this.geofenceMesh = this._uploadMesh(gMesh);
    }

    _updateStartPinMesh(pos) {
      if (!this.gl || !this.dynStartPin || !this.dynStartPinOpaque) return;
      const gl = this.gl;
      const key = pos ? `${pos.x.toFixed(2)},${pos.y.toFixed(2)},${pos.z.toFixed(2)}` : "none";
      if (key === this._lastStartPinKey) return;
      this._lastStartPinKey = key;

      const opaque = new MeshBuilder();
      const trans = new MeshBuilder();

      if (pos) {
        const { x, y, z } = pos;
        const gz = this._groundZ(x, y) + 0.08;
        opaque.addRingDuct(x, y, gz, gz + 0.09, 2.35, 2.75, 32, [0.18, 0.24, 0.28, 1.0], [0.18, 0.24, 0.28, 1.0], [0.24, 0.30, 0.34, 1.0]);
        opaque.addRingDuct(x, y, gz + 0.03, gz + 0.13, 1.65, 2.05, 32, [0.11, 0.58, 0.43, 1.0], [0.11, 0.58, 0.43, 1.0], [0.14, 0.68, 0.50, 1.0]);
        opaque.addCylinder(x, y, gz + 0.02, gz + 0.14, 0.45, 0.45, 20, [0.95, 0.97, 0.98, 1.0], 0.0, true);

        if (z > gz + 0.6) {
          const stemTop = Math.max(gz + 0.3, z - 0.35);
          const stemCol = [0.85, 0.94, 0.91, 0.38];
          trans.addQuad([x - 0.04, y, gz + 0.14], [x + 0.04, y, gz + 0.14], [x + 0.04, y, stemTop], [x - 0.04, y, stemTop], stemCol, 4.0);
          trans.addQuad([x, y - 0.04, gz + 0.14], [x, y + 0.04, gz + 0.14], [x, y + 0.04, stemTop], [x, y - 0.04, stemTop], stemCol, 4.0);

          const haloCol = [0.16, 0.66, 0.48, 0.58];
          const segs = 28;
          const rIn = 0.55, rOut = 0.68;
          for (let i = 0; i < segs; i++) {
            const a0 = (i / segs) * Math.PI * 2, a1 = ((i + 1) / segs) * Math.PI * 2;
            const c0 = Math.cos(a0), s0 = Math.sin(a0), c1 = Math.cos(a1), s1 = Math.sin(a1);
            trans.addQuad(
              [x + c0 * rIn, y + s0 * rIn, z - 0.10],
              [x + c0 * rOut, y + s0 * rOut, z - 0.10],
              [x + c1 * rOut, y + s1 * rOut, z - 0.10],
              [x + c1 * rIn, y + s1 * rIn, z - 0.10],
              haloCol, 4.0
            );
          }
        }
      }

      const oArr = opaque.toFloat32();
      gl.bindBuffer(gl.ARRAY_BUFFER, this.dynStartPinOpaque.vbo);
      gl.bufferData(gl.ARRAY_BUFFER, oArr, gl.DYNAMIC_DRAW);
      this.dynStartPinOpaque.count = oArr.length / 11;

      const tArr = trans.toFloat32();
      gl.bindBuffer(gl.ARRAY_BUFFER, this.dynStartPin.vbo);
      gl.bufferData(gl.ARRAY_BUFFER, tArr, gl.DYNAMIC_DRAW);
      this.dynStartPin.count = tArr.length / 11;
    }

    setOverlays({ geofence, trails, ghost } = {}) {
      if (typeof geofence === "boolean") this.showGeofence = geofence;
      if (typeof trails === "boolean") this.showDiagnostics = trails;
      if (typeof ghost === "boolean") this.showGhost = ghost;
      this._lastTrailKey = "";
      if (this.state && this.state.config) {
        this._updateDynamicTrailsAndWaypoints(this.state);
      }
    }

    setStartPreview(pos) {
      if (!pos || !Number.isFinite(Number(pos.x)) || !Number.isFinite(Number(pos.y))) {
        if (this._startPreview === null) return;
        this._startPreview = null;
        this._preStartUserMoved = false;
        this._preStartTarget = this._defaultOverviewTarget(this.worldId);
        this._updateStartPinMesh(null);
        return;
      }
      const x = Number(pos.x);
      const y = Number(pos.y);
      const z = Number.isFinite(Number(pos.z)) ? Number(pos.z) : 20.0;
      if (
        this._startPreview &&
        Math.abs(this._startPreview.x - x) < 1e-3 &&
        Math.abs(this._startPreview.y - y) < 1e-3 &&
        Math.abs(this._startPreview.z - z) < 1e-3
      ) {
        return;
      }
      this._startPreview = { x, y, z };
      this._preStartUserMoved = false;
      this._preStartTarget = {
        target: { x, y, z },
        dist: 12.0,
        pitch: 0.62,
        yaw: -2.15,
      };
      this._updateStartPinMesh(this._startPreview);
    }

    surfaceHeightAt(x, y) {
      const baseTerrain = terrainHeight(x, y);
      if (!this.nyScene || !Number.isFinite(x) || !Number.isFinite(y)) return baseTerrain;
      const { vertices: v, indices, batches } = this.nyScene;
      let best = baseTerrain;
      for (let bi = 0; bi < batches.length; bi++) {
        const b = batches[bi];
        if (b.pass === 3 || !b.bounds) continue; // skip water pass
        if (x < b.bounds[0] || x > b.bounds[3] || y < b.bounds[1] || y > b.bounds[4]) continue;
        if (b.bounds[5] <= best) continue;
        const end = b.firstIndex + b.count;
        for (let i = b.firstIndex; i < end; i += 3) {
          const a = indices[i] * 12, bb = indices[i + 1] * 12, c = indices[i + 2] * 12;
          const ax = v[a], ay = v[a + 1], az = v[a + 2];
          const bx = v[bb] - ax, by = v[bb + 1] - ay;
          const cx = v[c] - ax, cy = v[c + 1] - ay;
          const det = bx * cy - by * cx;
          if (Math.abs(det) < 1e-7) continue;
          const px = x - ax, py = y - ay;
          const u = (px * cy - py * cx) / det;
          if (u < -1e-6 || u > 1.000001) continue;
          const w = (bx * py - by * px) / det;
          if (w < -1e-6 || u + w > 1.000001) continue;
          const z = az + u * (v[bb + 2] - az) + w * (v[c + 2] - az);
          if (z > best) best = z;
        }
      }
      return best;
    }

    _surfaceHeightCached(x, y) {
      const key = `${Math.round(x * 0.5)},${Math.round(y * 0.5)}`;
      const cached = this._surfaceHeightCache.get(key);
      if (cached !== undefined) return cached;
      const h = this.surfaceHeightAt(x, y);
      if (this._surfaceHeightCache.size > 512) this._surfaceHeightCache.clear();
      this._surfaceHeightCache.set(key, h);
      return h;
    }

    _groundZ(x, y) {
      return Math.max(terrainHeight(x, y), this._surfaceHeightCached(x, y));
    }

    toGeographic(x, y) { return toGeographic(x, y); }
    toLocal(lon, lat) { return toLocal(lon, lat); }

    _getActiveStartPreview() {
      if (this._startPreview && Number.isFinite(this._startPreview.x) && Number.isFinite(this._startPreview.y)) {
        return this._startPreview;
      }
      const sl = this.state && this.state.start_location;
      if (this.state && this.state.start_location_selected && sl && Number.isFinite(Number(sl.x)) && Number.isFinite(Number(sl.y))) {
        return {
          x: Number(sl.x),
          y: Number(sl.y),
          z: Number.isFinite(Number(sl.z)) ? Number(sl.z) : 20.0,
        };
      }
      return null;
    }

    _updateDynamicTrailsAndWaypoints(state) {
      if (!this.gl || !state) return;
      const gl = this.gl;
      const hist = (state.history && state.history.telemetry) || [];
      const latestT = state.latest ? state.latest.time_s : -1;
      const isSpoofActive = Boolean(state.latest && state.latest.attack_active && state.latest.attack_type === "gnss_spoofing");
      const trailKey = `${hist.length}:${latestT}:${state.latest ? state.latest.e_k.toFixed(1) : 0}:${this.showGhost}:${isSpoofActive}`;

      if (trailKey !== this._lastTrailKey) {
        this._lastTrailKey = trailKey;
        const tm = new MeshBuilder();

        if (hist.length >= 2) {
          const ribbonHalfW = 0.06;
          for (let i = 1; i < hist.length; i++) {
            const a = hist[i - 1].p_reference;
            const b = hist[i].p_reference;
            const dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
            const dl = Math.hypot(dx, dy);
            const dl3 = Math.hypot(dx, dy, dz);
            if (dl3 < 0.20) continue;
            const nx = dl >= 0.02 ? (-dy / dl) * ribbonHalfW : ribbonHalfW;
            const ny = dl >= 0.02 ? (dx / dl) * ribbonHalfW : 0.0;
            const pCol = [0.14, 0.54, 0.45, 0.48];
            tm.addQuad([a.x - nx, a.y - ny, a.z], [a.x + nx, a.y + ny, a.z], [b.x + nx, b.y + ny, b.z], [b.x - nx, b.y - ny, b.z], pCol, 4.0);
            tm.addQuad([a.x, a.y, a.z - 0.035], [a.x, a.y, a.z + 0.035], [b.x, b.y, b.z + 0.035], [b.x, b.y, b.z - 0.035], [0.14, 0.54, 0.45, 0.36], 4.0);
          }

          if (this.showGhost || isSpoofActive) {
            for (let i = 2; i < hist.length; i += 2) {
              if (hist[i].e_k < 2.2) continue;
              const a = hist[i - 1].p_reported;
              const b = hist[i].p_reported;
              const dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
              const dl = Math.hypot(dx, dy);
              if (Math.hypot(dx, dy, dz) < 0.02) continue;
              const nx = dl >= 0.02 ? (-dy / dl) * 0.07 : 0.07;
              const ny = dl >= 0.02 ? (dx / dl) * 0.07 : 0.0;
              tm.addQuad([a.x - nx, a.y - ny, a.z], [a.x + nx, a.y + ny, a.z], [b.x + nx, b.y + ny, b.z], [b.x - nx, b.y - ny, b.z], [0.88, 0.32, 0.28, 0.78], 4.0);
            }
          }
        }

        if (state.latest && state.latest.e_k > 2.0 && this.showGhost) {
          const r = state.latest.p_reference, p = state.latest.p_reported;
          tm.addQuad([r.x, r.y, r.z - 0.08], [r.x, r.y, r.z + 0.08], [p.x, p.y, p.z + 0.08], [p.x, p.y, p.z - 0.08], [0.92, 0.74, 0.22, 0.80], 4.0);
        }

        gl.bindBuffer(gl.ARRAY_BUFFER, this.dynTrail.vbo);
        const tArr = tm.toFloat32();
        gl.bufferData(gl.ARRAY_BUFFER, tArr, gl.DYNAMIC_DRAW);
        this.dynTrail.count = tArr.length / 11;
      }

      // Dedicated GPS Spoofing 3D visual overlay (cleared immediately once spoofing ends)
      const showSpoofOverlay = Boolean(state.latest && (this.showGhost || isSpoofActive) && state.latest.e_k > 1.8);
      const spoofKey = showSpoofOverlay
        ? `on:${hist.length}:${latestT}:${state.latest.e_k.toFixed(1)}`
        : "off";
      if (spoofKey !== this._lastSpoofKey) {
        this._lastSpoofKey = spoofKey;
        const sm = new MeshBuilder();
        if (showSpoofOverlay) {
          const r = state.latest.p_reference;
          const p = state.latest.p_reported;
          const dx = p.x - r.x, dy = p.y - r.y;
          const dl = Math.hypot(dx, dy);
          const nx = dl >= 0.05 ? (-dy / dl) * 0.11 : 0.11;
          const ny = dl >= 0.05 ? (dx / dl) * 0.11 : 0.0;
          // Orthogonal amber-crimson divergence tether connecting real drone to spoofed GPS ghost
          const beamCol = [0.98, 0.72, 0.18, 0.88];
          sm.addQuad([r.x, r.y, r.z - 0.09], [r.x, r.y, r.z + 0.09], [p.x, p.y, p.z + 0.09], [p.x, p.y, p.z - 0.09], beamCol, 4.0);
          sm.addQuad([r.x - nx, r.y - ny, r.z], [r.x + nx, r.y + ny, r.z], [p.x + nx, p.y + ny, p.z], [p.x - nx, p.y - ny, p.z], [0.96, 0.34, 0.28, 0.78], 4.0);

          // Ground-projection ring & vertical drop line beneath the false GPS fix
          const gz = Math.max(WATER_LEVEL, this._groundZ(p.x, p.y)) + 0.16;
          if (p.z > gz + 0.4) {
            const dropCol = [0.94, 0.30, 0.28, 0.45];
            sm.addQuad([p.x - 0.06, p.y, gz], [p.x + 0.06, p.y, gz], [p.x + 0.06, p.y, p.z], [p.x - 0.06, p.y, p.z], dropCol, 4.0);
            sm.addQuad([p.x, p.y - 0.06, gz], [p.x, p.y + 0.06, gz], [p.x, p.y + 0.06, p.z], [p.x, p.y - 0.06, p.z], dropCol, 4.0);
          }
          const segs = 28, rIn = 1.05, rOut = 1.40;
          const ringCol = [0.96, 0.28, 0.26, 0.78];
          for (let i = 0; i < segs; i++) {
            const a0 = (i / segs) * Math.PI * 2, a1 = ((i + 1) / segs) * Math.PI * 2;
            sm.addQuad(
              [p.x + Math.cos(a0) * rIn, p.y + Math.sin(a0) * rIn, gz],
              [p.x + Math.cos(a0) * rOut, p.y + Math.sin(a0) * rOut, gz],
              [p.x + Math.cos(a1) * rOut, p.y + Math.sin(a1) * rOut, gz],
              [p.x + Math.cos(a1) * rIn, p.y + Math.sin(a1) * rIn, gz],
              ringCol, 4.0
            );
          }

          // Recent crimson spoofed-GPS path ribbon so divergence is immediately clear even with full trails off
          if (hist.length >= 2) {
            const startIdx = Math.max(1, hist.length - 180);
            for (let i = startIdx; i < hist.length; i += 2) {
              if (hist[i].e_k < 1.8) continue;
              const a = hist[i - 1].p_reported;
              const b = hist[i].p_reported;
              const sdx = b.x - a.x, sdy = b.y - a.y, sdz = b.z - a.z;
              const sdl = Math.hypot(sdx, sdy);
              if (Math.hypot(sdx, sdy, sdz) < 0.05) continue;
              const snx = sdl >= 0.02 ? (-sdy / sdl) * 0.08 : 0.08;
              const sny = sdl >= 0.02 ? (sdx / sdl) * 0.08 : 0.0;
              sm.addQuad([a.x - snx, a.y - sny, a.z], [a.x + snx, a.y + sny, a.z], [b.x + snx, b.y + sny, b.z], [b.x - snx, b.y - sny, b.z], [0.94, 0.28, 0.26, 0.72], 4.0);
            }
          }
        }
        gl.bindBuffer(gl.ARRAY_BUFFER, this.dynSpoofBeam.vbo);
        const sArr = sm.toFloat32();
        gl.bufferData(gl.ARRAY_BUFFER, sArr, gl.DYNAMIC_DRAW);
        this.dynSpoofBeam.count = sArr.length / 11;
      }

      // Dedicated Communication Loss / DoS & Failsafe RTH 3D visual overlay
      const isUnauthCmdActive = Boolean(
        state.latest &&
        state.latest.attack_active &&
        state.latest.attack_type === "unauthorized_cmd"
      );
      const isDosActive = Boolean(
        state.latest &&
        !isUnauthCmdActive &&
        ((state.latest.attack_active && state.latest.attack_type === "comms_dos") ||
          state.latest.flight_mode === "CONTINGENCY_HOVER" ||
          state.latest.flight_mode === "CONTINGENCY_RTH")
      );
      const dosKey = isDosActive
        ? `on:${latestT}:${state.latest.flight_mode}:${Math.round(state.latest.link_health * 20)}`
        : "off";
      if (dosKey !== this._lastDosKey) {
        this._lastDosKey = dosKey;
        const dm = new MeshBuilder();
        if (isDosActive) {
          const p = state.latest.p_reference;
          const isRth = state.latest.flight_mode === "CONTINGENCY_RTH";
          const isHover = state.latest.flight_mode === "CONTINGENCY_HOVER";
          const ringCol = isRth
            ? [0.96, 0.30, 0.24, 0.82]
            : (isHover ? [0.98, 0.62, 0.16, 0.80] : [0.95, 0.72, 0.22, 0.65]);
          const segs = 28;
          // Concentric RF-loss / failsafe indicator rings around the UAV
          for (const [rIn, rOut, zOff, alphaScale] of [
            [0.85, 1.02, 0.0, 1.0],
            [1.45, 1.56, 0.04, 0.55],
          ]) {
            const c = [ringCol[0], ringCol[1], ringCol[2], ringCol[3] * alphaScale];
            for (let i = 0; i < segs; i++) {
              if (!isRth && i % 2 === 1) continue; // dashed ring during partial/hover; solid alert ring on RTH
              const a0 = (i / segs) * Math.PI * 2, a1 = ((i + 1) / segs) * Math.PI * 2;
              dm.addQuad(
                [p.x + Math.cos(a0) * rIn, p.y + Math.sin(a0) * rIn, p.z + zOff],
                [p.x + Math.cos(a0) * rOut, p.y + Math.sin(a0) * rOut, p.z + zOff],
                [p.x + Math.cos(a1) * rOut, p.y + Math.sin(a1) * rOut, p.z + zOff],
                [p.x + Math.cos(a1) * rIn, p.y + Math.sin(a1) * rIn, p.z + zOff],
                c, 4.0
              );
            }
          }
          // When CONTINGENCY_RTH is active, draw a dashed amber return path back to the home launch point
          if (isRth) {
            const homeArr = state.start_location
              ? [state.start_location.x, state.start_location.y, state.start_location.z]
              : state.config.site.default_start;
            const hx = homeArr[0], hy = homeArr[1], hz = homeArr[2];
            const rthSegs = 24;
            const rthCol = [0.98, 0.60, 0.16, 0.82];
            for (let s = 0; s < rthSegs; s += 2) {
              const t0 = s / rthSegs, t1 = (s + 1) / rthSegs;
              const ax = lerp(p.x, hx, t0), ay = lerp(p.y, hy, t0), az = lerp(p.z, hz, t0);
              const bx = lerp(p.x, hx, t1), by = lerp(p.y, hy, t1), bz = lerp(p.z, hz, t1);
              dm.addQuad([ax, ay, az - 0.10], [ax, ay, az + 0.10], [bx, by, bz + 0.10], [bx, by, bz - 0.10], rthCol, 4.0);
            }
          }
        }
        gl.bindBuffer(gl.ARRAY_BUFFER, this.dynDosEffect.vbo);
        const dArr = dm.toFloat32();
        gl.bufferData(gl.ARRAY_BUFFER, dArr, gl.DYNAMIC_DRAW);
        this.dynDosEffect.count = dArr.length / 11;
      }

      // Dedicated Replay Attack 3D visual overlay (violet segmented replay-loop halo + velocity ghost arrow)
      const isReplayActive = Boolean(state.latest && state.latest.attack_active && state.latest.attack_type === "replay");
      const replayKey = isReplayActive ? `on:${latestT}` : "off";
      if (replayKey !== this._lastReplayKey) {
        this._lastReplayKey = replayKey;
        const rm = new MeshBuilder();
        if (isReplayActive) {
          const p = state.latest.p_reference;
          const v = state.latest.velocity || { x: 0, y: 0, z: 0 };
          const segs = 24;
          const phase = (latestT * 2.2) % (Math.PI * 2);
          // Rotating violet-magenta double arc halo indicating looped stale commands
          for (const [rIn, rOut, zOff, col] of [
            [0.92, 1.12, 0.04, [0.76, 0.32, 0.96, 0.84]],
            [1.36, 1.48, -0.04, [0.56, 0.28, 0.92, 0.56]],
          ]) {
            for (let i = 0; i < segs; i++) {
              if (i % 6 >= 4) continue; // 4-arc replay loop pattern
              const a0 = phase + (i / segs) * Math.PI * 2;
              const a1 = phase + ((i + 1) / segs) * Math.PI * 2;
              rm.addQuad(
                [p.x + Math.cos(a0) * rIn, p.y + Math.sin(a0) * rIn, p.z + zOff],
                [p.x + Math.cos(a0) * rOut, p.y + Math.sin(a0) * rOut, p.z + zOff],
                [p.x + Math.cos(a1) * rOut, p.y + Math.sin(a1) * rOut, p.z + zOff],
                [p.x + Math.cos(a1) * rIn, p.y + Math.sin(a1) * rIn, p.z + zOff],
                col, 4.0
              );
            }
          }
          // Direction vector showing stale replayed command velocity pushing the UAV
          const spd = Math.hypot(v.x, v.y, v.z);
          if (spd > 0.35) {
            const len = clamp(spd * 0.85, 1.4, 6.5);
            const tx = p.x + (v.x / spd) * len;
            const ty = p.y + (v.y / spd) * len;
            const tz = p.z + (v.z / spd) * len;
            const dl = Math.hypot(tx - p.x, ty - p.y);
            const nx = dl >= 0.05 ? (-(ty - p.y) / dl) * 0.10 : 0.10;
            const ny = dl >= 0.05 ? ((tx - p.x) / dl) * 0.10 : 0.0;
            const vecCol = [0.84, 0.42, 0.98, 0.86];
            rm.addQuad([p.x, p.y, p.z - 0.08], [p.x, p.y, p.z + 0.08], [tx, ty, tz + 0.08], [tx, ty, tz - 0.08], vecCol, 4.0);
            rm.addQuad([p.x - nx, p.y - ny, p.z], [p.x + nx, p.y + ny, p.z], [tx + nx, ty + ny, tz], [tx - nx, ty - ny, tz], vecCol, 4.0);
          }
        }
        gl.bindBuffer(gl.ARRAY_BUFFER, this.dynReplayEffect.vbo);
        const rArr = rm.toFloat32();
        gl.bufferData(gl.ARRAY_BUFFER, rArr, gl.DYNAMIC_DRAW);
        this.dynReplayEffect.count = rArr.length / 11;
      }

      // Dedicated Unauthorized Command 3D visual overlay:
      // - Auth Enabled (Rejected): Emerald octagonal Auth Shield ring around UAV
      // - Auth Disabled (Accepted / Hijacked): Sharp crimson-orange hijack diamond + dashed hijack vector
      const atkCfg = state.config && state.config.attack ? state.config.attack : {};
      const isUnauthActive = Boolean(
        state.latest &&
        ((state.latest.attack_active && state.latest.attack_type === "unauthorized_cmd" && state.latest.command_response) ||
          state.latest.flight_mode === "UNAUTH_DIVERT")
      );
      const unauthKey = isUnauthActive
        ? `on:${latestT}:${atkCfg.unauth_command}:${Boolean(atkCfg.target_requires_auth)}:${state.latest.flight_mode}:${state.latest.command_response?.status || ""}`
        : "off";
      if (unauthKey !== this._lastUnauthKey) {
        this._lastUnauthKey = unauthKey;
        const um = new MeshBuilder();
        if (isUnauthActive) {
          const p = state.latest.p_reference;
          const authProtected = state.latest.command_response?.status === "REJECTED" && state.latest.flight_mode !== "UNAUTH_DIVERT";
          if (authProtected) {
            // Emerald octagonal auth-check ring showing simulated command rejection
            const segs = 8, rIn = 1.05, rOut = 1.24;
            const shieldCol = [0.12, 0.78, 0.52, 0.84];
            for (let i = 0; i < segs; i++) {
              const a0 = (i / segs) * Math.PI * 2, a1 = ((i + 1) / segs) * Math.PI * 2;
              um.addQuad(
                [p.x + Math.cos(a0) * rIn, p.y + Math.sin(a0) * rIn, p.z + 0.03],
                [p.x + Math.cos(a0) * rOut, p.y + Math.sin(a0) * rOut, p.z + 0.03],
                [p.x + Math.cos(a1) * rOut, p.y + Math.sin(a1) * rOut, p.z + 0.03],
                [p.x + Math.cos(a1) * rIn, p.y + Math.sin(a1) * rIn, p.z + 0.03],
                shieldCol, 4.0
              );
            }
          } else {
            // Crimson-orange hijack diamond around UAV
            const segs = 4, rIn = 1.02, rOut = 1.26;
            const hijackCol = [0.98, 0.28, 0.16, 0.88];
            const rot = (latestT * 1.4) % (Math.PI * 2);
            for (let i = 0; i < segs; i++) {
              const a0 = rot + (i / segs) * Math.PI * 2, a1 = rot + ((i + 1) / segs) * Math.PI * 2;
              um.addQuad(
                [p.x + Math.cos(a0) * rIn, p.y + Math.sin(a0) * rIn, p.z + 0.04],
                [p.x + Math.cos(a0) * rOut, p.y + Math.sin(a0) * rOut, p.z + 0.04],
                [p.x + Math.cos(a1) * rOut, p.y + Math.sin(a1) * rOut, p.z + 0.04],
                [p.x + Math.cos(a1) * rIn, p.y + Math.sin(a1) * rIn, p.z + 0.04],
                hijackCol, 4.0
              );
            }
            // Dashed hijack vector to forged destination (DIVERT or RTH)
            const cmd = atkCfg.unauth_command || "RTH";
            let tgt = null;
            if (cmd === "DIVERT" || state.latest.flight_mode === "UNAUTH_DIVERT") {
              const fallbackDivert = this.worldId === "ny_i95"
                ? (p.y < -350 ? { x: -520, y: -520, z: Math.max(96, p.z) } : { x: -110, y: 45, z: Math.max(26, p.z) })
                : { x: -110, y: 95, z: 25 };
              tgt = state.latest.unauth_target || fallbackDivert;
            } else if (cmd === "RTH") {
              if (state.latest.unauth_target) {
                tgt = state.latest.unauth_target;
              } else {
                const homeArr = state.start_location
                  ? [state.start_location.x, state.start_location.y, state.start_location.z]
                  : state.config.site.default_start;
                tgt = { x: homeArr[0], y: homeArr[1], z: homeArr[2] };
              }
            }
            if (tgt) {
              const lineSegs = 24;
              for (let s = 0; s < lineSegs; s += 2) {
                const t0 = s / lineSegs, t1 = (s + 1) / lineSegs;
                const ax = lerp(p.x, tgt.x, t0), ay = lerp(p.y, tgt.y, t0), az = lerp(p.z, tgt.z, t0);
                const bx = lerp(p.x, tgt.x, t1), by = lerp(p.y, tgt.y, t1), bz = lerp(p.z, tgt.z, t1);
                um.addQuad([ax, ay, az - 0.11], [ax, ay, az + 0.11], [bx, by, bz + 0.11], [bx, by, bz - 0.11], hijackCol, 4.0);
              }
            }
          }
        }
        gl.bindBuffer(gl.ARRAY_BUFFER, this.dynUnauthEffect.vbo);
        const uArr = um.toFloat32();
        gl.bufferData(gl.ARRAY_BUFFER, uArr, gl.DYNAMIC_DRAW);
        this.dynUnauthEffect.count = uArr.length / 11;
      }

      const s0 = state.start_location
        ? [state.start_location.x, state.start_location.y, state.start_location.z]
        : state.config.site.default_start;
      const wpKey = JSON.stringify([s0, state.waypoints || []]);
      if (wpKey !== this._lastWpKey) {
        this._lastWpKey = wpKey;
        const wm = new MeshBuilder();
        const wps = [{ x: s0[0], y: s0[1], z: s0[2] }, ...(state.waypoints || [])];
        for (let i = 0; i < wps.length; i++) {
          const w = wps[i];
          if (i > 0) {
            const col = i === wps.length - 1 ? [0.16, 0.68, 0.46, 0.80] : [0.24, 0.60, 0.76, 0.75];
            wm.addRingDuct(w.x, w.y, w.z - 0.22, w.z + 0.22, 1.8, 2.25, 16, col, col, col);
            const gz = Math.max(WATER_LEVEL, terrainHeight(w.x, w.y));
            wm.addBox(w.x - 0.06, w.x + 0.06, w.y - 0.06, w.y + 0.06, gz, w.z - 0.22, [col[0], col[1], col[2], 0.30], 4.0);
          }
          if (i < wps.length - 1) {
            const n = wps[i + 1];
            const segs = 12;
            for (let s = 0; s < segs; s += 2) {
              const t0 = s / segs, t1 = (s + 1) / segs;
              const ax = lerp(w.x, n.x, t0), ay = lerp(w.y, n.y, t0), az = lerp(w.z, n.z, t0);
              const bx = lerp(w.x, n.x, t1), by = lerp(w.y, n.y, t1), bz = lerp(w.z, n.z, t1);
              wm.addQuad([ax, ay, az - 0.10], [ax, ay, az + 0.10], [bx, by, bz + 0.10], [bx, by, bz - 0.10], [0.46, 0.66, 0.78, 0.50], 4.0);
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
          const hit = this._pickScene(e);
          if (hit) this.onAddWaypoint([hit.x, hit.y, Math.ceil(hit.z + 6)]);
          return;
        }
        if (this.mouseSteerEnabled && document.pointerLockElement !== this.canvas && e.button === 0) {
          this.canvas.requestPointerLock();
          return;
        }
        this.startClick = e.button === 0 && !e.shiftKey && this.state?.session_started === false
          ? [e.clientX, e.clientY] : null;
        this.dragging = true;
        this.panning = e.shiftKey || e.button === 2;
        this.lastX = e.clientX;
        this.lastY = e.clientY;
      });
      this.canvas.addEventListener("dblclick", () => {
        const awaitingStart = Boolean(this.state && this.state.session_started === false);
        if (!awaitingStart && (this.cameraMode === "chase" || this.cameraMode === "inspect") && document.pointerLockElement !== this.canvas) {
          this.mouseSteerEnabled = true;
          this.canvas.requestPointerLock?.();
        }
      });
      window.addEventListener("mouseup", e => {
        if (this.startClick && e.target === this.canvas && e.button === 0) {
          const hit = this._pickScene(e);
          if (hit) this.onPickStart?.(hit);
        }
        this.startClick = null;
        this.dragging = false;
      });
      window.addEventListener("mousemove", (e) => {
        if (document.pointerLockElement === this.canvas) {
          // Direct 60 FPS third-person mouse-aim rotation around the drone
          const yawDelta = -e.movementX * 0.0042;
          if (this._chaseYawRad !== null) {
            this._chaseYawRad = this._wrapRad(this._chaseYawRad + yawDelta);
          }
          this._manualLookTimer = 0.35;
          this._chasePitchRad = clamp(this._chasePitchRad + e.movementY * 0.0038, -0.22, 0.98);
          this._pendingMouseDeltaX = clamp(this._pendingMouseDeltaX + e.movementX, -180, 180);
          return;
        }
        if (!this.dragging) return;
        if (this.startClick && Math.hypot(e.clientX-this.startClick[0], e.clientY-this.startClick[1]) > 3) {
          this.startClick = null;
        }
        const dx = e.clientX - this.lastX;
        const dy = e.clientY - this.lastY;
        this.lastX = e.clientX;
        this.lastY = e.clientY;
        if (dx === 0 && dy === 0) return;
        const awaitingStart = Boolean(this.state && this.state.session_started === false);
        if (awaitingStart) this._preStartUserMoved = true;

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
        } else if ((this.cameraMode === "chase" || this.cameraMode === "inspect") && !awaitingStart) {
          // Stay in Chase / Inspect mode! Orbit world-space yaw directly around the moving drone.
          if (this._chaseYawRad === null) {
            this._chaseYawRad = this.getChaseHeadingRad();
          }
          this._chaseYawRad = this._wrapRad(this._chaseYawRad - dx * 0.0062);
          this._chasePitchRad = clamp(this._chasePitchRad + dy * 0.0055, -0.25, 1.05);
          this._manualLookTimer = this.cameraMode === "inspect" ? 1.6 : 1.25;
        } else {
          this.yaw -= dx * 0.0065;
          this.pitch = clamp(this.pitch + dy * 0.0065, 0.06, 1.46);
        }
      });
      this.canvas.addEventListener("wheel", (e) => {
        e.preventDefault();
        const awaitingStart = Boolean(this.state && this.state.session_started === false);
        if (awaitingStart) this._preStartUserMoved = true;
        if (this.cameraMode === "chase" && !awaitingStart) {
          this.chaseDist = clamp(this.chaseDist * (e.deltaY > 0 ? 1.1 : 0.9), 0.95, 22.0);
          return;
        }
        if (this.cameraMode === "inspect" && !awaitingStart) {
          this.inspectDist = clamp(this.inspectDist * (e.deltaY > 0 ? 1.1 : 0.9), 0.55, 8.5);
          return;
        }
        this.dist = clamp(this.dist * (e.deltaY > 0 ? 1.12 : 0.89), 0.65, 460.0);
      }, { passive: false });
      this.canvas.addEventListener("contextmenu", (e) => e.preventDefault());

      window.addEventListener("keydown", (e) => {
        if (["INPUT", "SELECT", "TEXTAREA"].includes(document.activeElement.tagName)) return;
        const k = e.key.toLowerCase();
        this.camKeys.add(k);
        if (k === "v" && (this.cameraMode === "chase" || this.cameraMode === "inspect")) {
          // Instant camera recenter behind drone (like 'V' / R3 in games)
          const yawDeg = this._smoothAtt
            ? this._smoothAtt.yaw_deg
            : (this.state && this.state.latest && this.state.latest.attitude ? this.state.latest.attitude.yaw_deg : 35.0);
          this._chaseYawRad = (yawDeg * Math.PI) / 180;
          this._chasePitchRad = 0.26;
          this._manualLookTimer = 0.0;
        }
      });
      window.addEventListener("keyup", (e) => {
        this.camKeys.delete(e.key.toLowerCase());
      });
    }

    _pickScene(e) {
      if (!this._lastVP || !this.nyScene) return null;
      const rect = this.canvas.getBoundingClientRect();
      const nx = 2*(e.clientX-rect.left)/rect.width-1, ny = 1-2*(e.clientY-rect.top)/rect.height;
      const inverse = new DOMMatrix(Array.from(this._lastVP)).inverse();
      const unproject = z => {
        const p = inverse.transformPoint({ x: nx, y: ny, z, w: 1 });
        return [p.x/p.w, p.y/p.w, p.z/p.w];
      };
      const [ox,oy,oz] = unproject(-1), far = unproject(1);
      const dx = far[0]-ox, dy = far[1]-oy, dz = far[2]-oz;
      const {vertices: v, indices} = this.nyScene;
      let closest = Infinity;
      // Intersect the camera ray with the rendered mesh, keeping the first
      // visible surface. This runs only on a click, never in the frame loop.
      for (let i = 0; i < indices.length; i += 3) {
        const a = indices[i]*12, b = indices[i+1]*12, c = indices[i+2]*12;
        const bx = v[b]-v[a], by = v[b+1]-v[a+1], bz = v[b+2]-v[a+2];
        const cx = v[c]-v[a], cy = v[c+1]-v[a+1], cz = v[c+2]-v[a+2];
        const px = dy*cz-dz*cy, py = dz*cx-dx*cz, pz = dx*cy-dy*cx;
        const det = bx*px+by*py+bz*pz;
        if (Math.abs(det) < 1e-8) continue;
        const tx = ox-v[a], ty = oy-v[a+1], tz = oz-v[a+2];
        const u = (tx*px+ty*py+tz*pz)/det;
        if (u < 0 || u > 1) continue;
        const qx = ty*bz-tz*by, qy = tz*bx-tx*bz, qz = tx*by-ty*bx;
        const w = (dx*qx+dy*qy+dz*qz)/det;
        if (w < 0 || u+w > 1) continue;
        const t = (cx*qx+cy*qy+cz*qz)/det;
        if (t >= 0 && t < closest) closest = t;
      }
      return closest <= 1 ? {x: ox+closest*dx, y: oy+closest*dy, z: oz+closest*dz} : null;
    }

    _wrapRad(a) {
      let r = (a + Math.PI) % (Math.PI * 2);
      if (r < 0) r += Math.PI * 2;
      return r - Math.PI;
    }

    getChaseHeadingRad() {
      if (this.cameraMode === "top") {
        return Math.PI * 0.5; // Screen-up = +North in top-down camera
      }
      if (this.cameraMode === "free") {
        return this.freeYaw;
      }
      if (this.cameraMode === "orbit") {
        return this._wrapRad(this.yaw + Math.PI);
      }
      if (this._chaseYawRad !== null && Number.isFinite(this._chaseYawRad)) {
        return this._chaseYawRad;
      }
      const yawDeg = this._smoothAtt
        ? this._smoothAtt.yaw_deg
        : (this.state && this.state.latest && this.state.latest.attitude ? this.state.latest.attitude.yaw_deg : 35.0);
      return (yawDeg * Math.PI) / 180;
    }

    getSmoothDroneYawDeg() {
      if (this._smoothAtt && Number.isFinite(this._smoothAtt.yaw_deg)) {
        return this._smoothAtt.yaw_deg;
      }
      return this.state && this.state.latest && this.state.latest.attitude
        ? this.state.latest.attitude.yaw_deg
        : 35.0;
    }

    isManualCameraAiming() {
      return document.pointerLockElement === this.canvas || this._manualLookTimer > 0.05;
    }

    setCameraMode(mode) {
      this.cameraMode = mode;
      const awaitingStart = Boolean(this.state && this.state.session_started === false);
      const previewPos = awaitingStart ? this._getActiveStartPreview() : null;
      if (mode === "chase") {
        this._smoothCamDist = null;
        this._manualLookTimer = 0.0;
        if (awaitingStart) this._preStartUserMoved = false;
      } else if (mode === "free") {
        if (previewPos) {
          this.freeEye = { x: previewPos.x - 14, y: previewPos.y - 14, z: previewPos.z + 6 };
          this.freeYaw = 0.78;
          this.freePitch = -0.25;
        } else if (!awaitingStart && this.state && this.state.latest) {
          const p = this.state.latest.p_reference;
          const yawR = (this.state.latest.attitude.yaw_deg * Math.PI) / 180;
          this.freeEye = { x: p.x - Math.cos(yawR) * 12, y: p.y - Math.sin(yawR) * 12, z: p.z + 5 };
          this.freeYaw = yawR;
          this.freePitch = -0.22;
        }
      } else if (mode === "inspect") {
        this._smoothCamDist = null;
        this._manualLookTimer = 0.0;
        if (awaitingStart) {
          this.dist = 1.08;
          this.pitch = 0.30;
          this.yaw = -2.50;
        } else if (this._chaseYawRad === null) {
          this._chaseYawRad = (this.getSmoothDroneYawDeg() * Math.PI) / 180;
        }
      } else if (mode === "orbit") {
        if (awaitingStart && !previewPos) {
          const ov = this._defaultOverviewTarget(this.worldId);
          this.target = { ...ov.target };
          this.dist = ov.dist;
          this.pitch = ov.pitch;
          this.yaw = ov.yaw;
          this._preStartUserMoved = false;
        } else if (awaitingStart && previewPos) {
          this.target = { ...previewPos };
          this.dist = 7.5;
          this.pitch = 0.98;
          this.yaw = -2.15;
          this._preStartUserMoved = false;
        } else {
          this.target = { x: -245, y: -625, z: 53 };
          this.dist = 155.0;
          this.pitch = 0.46;
          this.yaw = -2.35;
        }
      } else if (mode === "top") {
        const livePos = !awaitingStart
          ? (this._smoothRef || (this.state && this.state.latest && this.state.latest.p_reference))
          : null;
        this.target = livePos
          ? { x: livePos.x, y: livePos.y, z: livePos.z }
          : (previewPos ? { ...previewPos } : { ...this._defaultOverviewTarget(this.worldId).target });
        this.dist = livePos ? 160.0 : 285.0;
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
      const isRunning = Boolean(this.state && this.state.running && !this.state.finished);
      // Dead-reckon forward from the timestamp of the last received snapshot so 60-144 FPS frames
      // advance monotonically instead of rubber-banding backward between HTTP polls!
      const elapsed = isRunning && this._snapPerfMs > 0
        ? clamp((performance.now() - this._snapPerfMs) / 1000, 0.0, 0.11)
        : 0.0;

      const predX = l.p_reference.x + v.x * elapsed;
      const predY = l.p_reference.y + v.y * elapsed;
      const predZ = l.p_reference.z + v.z * elapsed;
      const predYaw = (l.attitude.yaw_deg + this._estYawRateDps * elapsed + 360) % 360;

      if (!this._smoothRef || Math.hypot(predX - this._smoothRef.x, predY - this._smoothRef.y) > 25) {
        this._smoothRef = { x: predX, y: predY, z: predZ };
        this._smoothRep = { ...l.p_reported };
        this._smoothAtt = { ...l.attitude, yaw_deg: predYaw };
        this._smoothVel = { x: v.x, y: v.y, z: v.z };
        return;
      }

      const posBlend = 1.0 - Math.exp(-dt * 22.0);
      const attBlend = 1.0 - Math.exp(-dt * 18.0);
      const velBlend = 1.0 - Math.exp(-dt * 12.0);

      this._smoothRef.x = lerp(this._smoothRef.x, predX, posBlend);
      this._smoothRef.y = lerp(this._smoothRef.y, predY, posBlend);
      this._smoothRef.z = lerp(this._smoothRef.z, predZ, posBlend);

      this._smoothVel.x = lerp(this._smoothVel.x, v.x, velBlend);
      this._smoothVel.y = lerp(this._smoothVel.y, v.y, velBlend);
      this._smoothVel.z = lerp(this._smoothVel.z, v.z, velBlend);

      this._smoothRep.x = lerp(this._smoothRep.x, l.p_reported.x + v.x * elapsed, posBlend);
      this._smoothRep.y = lerp(this._smoothRep.y, l.p_reported.y + v.y * elapsed, posBlend);
      this._smoothRep.z = lerp(this._smoothRep.z, l.p_reported.z + v.z * elapsed, posBlend);

      this._smoothAtt.roll_deg = lerp(this._smoothAtt.roll_deg, l.attitude.roll_deg, attBlend);
      this._smoothAtt.pitch_deg = lerp(this._smoothAtt.pitch_deg, l.attitude.pitch_deg, attBlend);
      const dyaw = ((predYaw - this._smoothAtt.yaw_deg + 540) % 360) - 180;
      this._smoothAtt.yaw_deg = (this._smoothAtt.yaw_deg + dyaw * attBlend + 360) % 360;
    }

    getCameraPose(dt) {
      const latest = this.state && this.state.latest;
      const awaitingStart = Boolean(this.state && this.state.session_started === false);
      const previewPos = awaitingStart ? this._getActiveStartPreview() : null;

      if (awaitingStart) {
        if (this.cameraMode === "free") {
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
          if (this.camKeys.has("q")) { this.freeEye.z = Math.max(this._groundZ(this.freeEye.x, this.freeEye.y) + 1.5, this.freeEye.z - spd); }
          return {
            eye: { ...this.freeEye },
            look: { x: this.freeEye.x + fx * 20, y: this.freeEye.y + fy * 20, z: this.freeEye.z + fz * 20 },
            up: { x: 0, y: 0, z: 1 },
          };
        }

        if (this.cameraMode === "top") {
          const camZ = Math.max(this._groundZ(this.target.x, this.target.y) + 20.0, this.target.z + this.dist);
          return {
            eye: { x: this.target.x, y: this.target.y - 0.01, z: camZ },
            look: { x: this.target.x, y: this.target.y, z: this.target.z },
            up: { x: 0, y: 1, z: 0 },
          };
        }

        if (this.cameraMode === "fpv" && previewPos) {
          return {
            eye: { x: previewPos.x + 0.16, y: previewPos.y, z: previewPos.z - 0.02 },
            look: { x: previewPos.x + 45, y: previewPos.y, z: previewPos.z - 2.5 },
            up: { x: 0, y: 0, z: 1 },
          };
        }

        if (this.cameraMode === "inspect" && previewPos) {
          this.target = { ...previewPos };
          const ex = this.target.x + this.dist * Math.cos(this.pitch) * Math.cos(this.yaw);
          const ey = this.target.y + this.dist * Math.cos(this.pitch) * Math.sin(this.yaw);
          const ez = Math.max(this._groundZ(ex, ey) + 1.0, this.target.z + this.dist * Math.sin(this.pitch));
          return { eye: { x: ex, y: ey, z: ez }, look: this.target, up: { x: 0, y: 0, z: 1 } };
        }

        if (!this._preStartUserMoved && this._preStartTarget) {
          const tgt = this._preStartTarget;
          if (!this._preStartCamInit) {
            this.target = { ...tgt.target };
            this.dist = tgt.dist;
            this.pitch = tgt.pitch;
            this.yaw = tgt.yaw;
            this._preStartCamInit = true;
          } else {
            const k = clamp(dt * 4.8, 0.05, 1.0);
            this.target.x = lerp(this.target.x, tgt.target.x, k);
            this.target.y = lerp(this.target.y, tgt.target.y, k);
            this.target.z = lerp(this.target.z, tgt.target.z, k);
            this.dist = lerp(this.dist, tgt.dist, k);
            this.pitch = lerp(this.pitch, tgt.pitch, k);
            let dy = ((tgt.yaw - this.yaw + Math.PI * 3) % (Math.PI * 2)) - Math.PI;
            this.yaw += dy * k;
          }
        }
        const ex = this.target.x + this.dist * Math.cos(this.pitch) * Math.cos(this.yaw);
        const ey = this.target.y + this.dist * Math.cos(this.pitch) * Math.sin(this.yaw);
        const minGroundZ = this._groundZ(ex, ey) + 1.5;
        const ez = Math.max(minGroundZ, this.target.z + this.dist * Math.sin(this.pitch));
        return { eye: { x: ex, y: ey, z: ez }, look: this.target, up: { x: 0, y: 0, z: 1 } };
      }

      const pSmooth = this._smoothRef || (latest && latest.p_reference);
      const attSmooth = this._smoothAtt || (latest && latest.attitude);
      if (this.cameraMode === "free") {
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
        if (this.camKeys.has("q")) { this.freeEye.z = Math.max(this._groundZ(this.freeEye.x, this.freeEye.y) + 1.5, this.freeEye.z - spd); }
        return {
          eye: { ...this.freeEye },
          look: { x: this.freeEye.x + fx * 20, y: this.freeEye.y + fy * 20, z: this.freeEye.z + fz * 20 },
          up: { x: 0, y: 0, z: 1 },
        };
      }

      if ((this.cameraMode === "chase" || this.cameraMode === "inspect") && pSmooth && attSmooth) {
        const isInspect = this.cameraMode === "inspect";
        const p = pSmooth;
        const sv = this._smoothVel || { x: 0, y: 0, z: 0 };
        const horizSpeed = Math.hypot(sv.x, sv.y);
        const followHeading = (attSmooth.yaw_deg * Math.PI) / 180;

        const pointerLocked = document.pointerLockElement === this.canvas;
        if (this._chaseYawRad === null) {
          this._chaseYawRad = followHeading;
        }

        if (!pointerLocked) {
          if (this.dragging) {
            this._manualLookTimer = isInspect ? 1.6 : 1.25;
          } else if (this._manualLookTimer > 0) {
            this._manualLookTimer = Math.max(0, this._manualLookTimer - dt);
          } else {
            // Smoothly rotate camera behind smoothed drone yaw (zero wind-gust velocity jitter)
            const alignSpeed = horizSpeed > 0.5 ? 7.2 : 5.0;
            const yawSlewing = 1.0 - Math.exp(-dt * alignSpeed);
            this._chaseYawRad = this._wrapRad(
              this._chaseYawRad + this._wrapRad(followHeading - this._chaseYawRad) * yawSlewing
            );
          }
        }

        const camYaw = this._chaseYawRad;
        const camPitch = this._chasePitchRad;
        const baseDist = isInspect ? this.inspectDist : this.chaseDist;
        const speedPull = isInspect ? clamp(horizSpeed * 0.015, 0.0, 0.16) : clamp(horizSpeed * 0.045, 0.0, 0.50);
        const targetDist = baseDist + speedPull;
        if (this._smoothCamDist === null) {
          this._smoothCamDist = targetDist;
        } else {
          this._smoothCamDist = lerp(this._smoothCamDist, targetDist, 1.0 - Math.exp(-dt * 10.0));
        }
        const cd = this._smoothCamDist;
        const horizDist = cd * Math.cos(camPitch);

        // Attach camera rigidly to the already 60-FPS-smoothed pivot `p` so the drone NEVER judders
        // forward/backward inside the camera frame between network polls!
        const ex = p.x - Math.cos(camYaw) * horizDist;
        const ey = p.y - Math.sin(camYaw) * horizDist;
        const minCamZ = Math.max(this._groundZ(ex, ey) + 0.8, WATER_LEVEL + 1.0);
        const eyePos = {
          x: ex,
          y: ey,
          z: Math.max(minCamZ, p.z + cd * Math.sin(camPitch) + (isInspect ? 0.05 : 0.16)),
        };
        const lookAhead = clamp(cd * 1.15, 1.6, 5.2);
        const lookPos = isInspect
          ? {
              x: p.x,
              y: p.y,
              z: p.z + 0.015,
            }
          : {
              x: p.x + Math.cos(camYaw) * lookAhead,
              y: p.y + Math.sin(camYaw) * lookAhead,
              z: p.z + 0.06 - Math.sin(camPitch) * (lookAhead * 0.34),
            };
        return { eye: eyePos, look: lookPos, up: { x: 0, y: 0, z: 1 } };
      }

      if (this.cameraMode === "fpv" && pSmooth && attSmooth) {
        const p = pSmooth;
        const yawR = (attSmooth.yaw_deg * Math.PI) / 180;
        const pitchR = (attSmooth.pitch_deg * Math.PI) / 180;
        return {
          eye: { x: p.x + Math.cos(yawR) * 0.18, y: p.y + Math.sin(yawR) * 0.18, z: p.z - 0.02 },
          look: {
            x: p.x + Math.cos(yawR) * 45,
            y: p.y + Math.sin(yawR) * 45,
            z: p.z - Math.sin(pitchR) * 25 - 2.5,
          },
          up: { x: 0, y: 0, z: 1 },
        };
      }

      if (this.cameraMode === "top") {
        if (pSmooth) {
          this.target.x = pSmooth.x;
          this.target.y = pSmooth.y;
          this.target.z = pSmooth.z;
        }
        const lookZ = pSmooth ? pSmooth.z : this.target.z;
        const camZ = Math.max(this._groundZ(this.target.x, this.target.y) + 20.0, lookZ + this.dist);
        return {
          eye: { x: this.target.x, y: this.target.y - 0.01, z: camZ },
          look: { x: this.target.x, y: this.target.y, z: lookZ },
          up: { x: 0, y: 1, z: 0 },
        };
      }

      const ex = this.target.x + this.dist * Math.cos(this.pitch) * Math.cos(this.yaw);
      const ey = this.target.y + this.dist * Math.cos(this.pitch) * Math.sin(this.yaw);
      const ez = Math.max(this._groundZ(ex, ey) + 1.0, this.target.z + this.dist * Math.sin(this.pitch));
      return { eye: { x: ex, y: ey, z: ez }, look: this.target, up: { x: 0, y: 0, z: 1 } };
    }

    render(state) {
      if (state === undefined) return;
      const prevStarted = this._lastSessionStarted;
      const nowStarted = state ? state.session_started : undefined;
      this.state = state;
      this._lastSessionStarted = nowStarted;

      const latest = state && state.latest;
      if (latest && typeof latest.time_s === "number") {
        if (latest.time_s !== this._snapTimeS) {
          const snapDt = latest.time_s - this._snapTimeS;
          if (snapDt > 0.005 && snapDt < 1.0 && this._snapYawDeg !== undefined && latest.attitude) {
            const rawRate = (((latest.attitude.yaw_deg - this._snapYawDeg + 540) % 360) - 180) / snapDt;
            this._estYawRateDps = lerp(this._estYawRateDps, clamp(rawRate, -130, 130), 0.55);
          } else {
            this._estYawRateDps = 0.0;
          }
          this._snapTimeS = latest.time_s;
          this._snapPerfMs = performance.now();
          this._snapYawDeg = latest.attitude ? latest.attitude.yaw_deg : undefined;
        } else if (!state.running) {
          this._estYawRateDps = 0.0;
        }
      }

      if (prevStarted === false && nowStarted === true) {
        this._startPreview = null;
        this._preStartUserMoved = false;
        this._updateStartPinMesh(null);
        this._smoothCamDist = null;
        const initYawDeg = state.latest && state.latest.attitude ? state.latest.attitude.yaw_deg : 35.0;
        this._chaseYawRad = (initYawDeg * Math.PI) / 180;
        this._manualLookTimer = 0.0;
        this._smoothRef = null;
        this._estYawRateDps = 0.0;
      } else if (prevStarted === true && nowStarted === false) {
        this._preStartUserMoved = false;
        this._preStartCamInit = false;
        this._lastBackendStartKey = "";
      }

      if (state && state.session_started === false) {
        const sl = state.start_location;
        const backendKey = (state.start_location_selected && sl && Number.isFinite(Number(sl.x)) && Number.isFinite(Number(sl.y)))
          ? `${Number(sl.x).toFixed(2)},${Number(sl.y).toFixed(2)},${Number(sl.z ?? 20).toFixed(2)}`
          : "none";
        if (backendKey !== this._lastBackendStartKey) {
          this._lastBackendStartKey = backendKey;
          if (backendKey !== "none") {
            this.setStartPreview(sl);
          } else {
            this.setStartPreview(null);
          }
        } else if (this._startPreview) {
          this._updateStartPinMesh(this._startPreview);
        }
      }

      if (state && state.config) {
        const backendWorld = state.config.site && state.config.site.world_id;
        if (backendWorld && backendWorld === "ny_i95" && backendWorld !== this.worldId) {
          this.setWorld(backendWorld);
        }
        this._ensureSiteMeshes(state.config.site, state.config.safety);
        this._updateDynamicTrailsAndWaypoints(state);
      }
    }

    _drawWorldMesh(mesh, modelMat, alpha = 1.0) {
      if (!mesh || mesh.count === 0) return;
      const gl = this.gl;
      gl.uniformMatrix4fv(this.worldLocs.uModel, false, modelMat);
      gl.uniform1f(this.worldLocs.uGlobalAlpha, alpha);
      gl.bindVertexArray(mesh.vao);
      gl.drawArrays(gl.TRIANGLES, 0, mesh.count);
    }

    _drawShadowWorldMesh(mesh, modelMat) {
      if (!mesh || mesh.count === 0) return;
      const gl = this.gl;
      gl.uniformMatrix4fv(this.shadowLocs.uModel, false, modelMat);
      gl.bindVertexArray(mesh.vao);
      gl.drawArrays(gl.TRIANGLES, 0, mesh.count);
    }

    _buildDroneBodyMatrix(pos, att, scale) {
      const yawR = (att.yaw_deg * Math.PI) / 180;
      const pitchR = (att.pitch_deg * Math.PI) / 180;
      const rollR = (att.roll_deg * Math.PI) / 180;
      const drawZ = Math.max(pos.z, 0.025 + 0.092 * scale);
      let baseM = mat4Multiply(mat4Translate(pos.x, pos.y, drawZ), mat4RotateZ(yawR));
      baseM = mat4Multiply(baseM, mat4RotateY(pitchR));
      baseM = mat4Multiply(baseM, mat4RotateX(rollR));
      return mat4Multiply(baseM, mat4Scale(scale, scale, scale));
    }

    _drawDroneShadow(pos, att, scale) {
      const gl = this.gl;
      const bodyM = this._buildDroneBodyMatrix(pos, att, scale);
      if (this.pbrDrone) {
        const pd = this.pbrDrone;
        gl.bindVertexArray(pd.vao);
        gl.uniformMatrix4fv(this.shadowLocs.uModel, false, bodyM);
        gl.drawElements(gl.TRIANGLES, pd.groups[0].count, gl.UNSIGNED_INT, pd.groups[0].firstIndex * 4);
        for (let i = 0; i < 4; i++) {
          const [hx, hy] = pd.hubs[i];
          let rm = mat4Multiply(bodyM, mat4Translate(hx, hy, 0));
          rm = mat4Multiply(rm, mat4RotateZ(this._propAngles[i]));
          gl.uniformMatrix4fv(this.shadowLocs.uModel, false, rm);
          gl.drawElements(gl.TRIANGLES, pd.groups[i + 1].count, gl.UNSIGNED_INT, pd.groups[i + 1].firstIndex * 4);
        }
      } else {
        this._drawShadowWorldMesh(this.droneFallbackMesh, bodyM);
      }
    }

    _drawDronePBR(pos, att, scale, vp, lightVP, eye, sunDir, shadowRadius, isGhost) {
      const gl = this.gl;
      const bodyM = this._buildDroneBodyMatrix(pos, att, scale);

      if (!this.pbrDrone) {
        gl.useProgram(this.worldProg);
        this._drawWorldMesh(isGhost ? this.droneGhostFallbackMesh : this.droneFallbackMesh, bodyM, 1.0);
        return;
      }

      const pd = this.pbrDrone;
      gl.useProgram(this.droneProg);
      gl.uniformMatrix4fv(this.droneLocs.uViewProj, false, vp);
      gl.uniformMatrix4fv(this.droneLocs.uLightVP, false, lightVP);
      gl.uniform3f(this.droneLocs.uEyePos, eye.x, eye.y, eye.z);
      gl.uniform3fv(this.droneLocs.uSunDir, sunDir);
      gl.uniform1i(this.droneLocs.uGhostMode, isGhost ? 1 : 0);
      gl.uniform1f(this.droneLocs.uShadowRadius, shadowRadius);

      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, this.shadowTex);
      gl.uniform1i(this.droneLocs.uShadowMap, 0);

      gl.activeTexture(gl.TEXTURE1);
      gl.bindTexture(gl.TEXTURE_2D, isGhost ? this._whiteTex : pd.texDiff);
      gl.uniform1i(this.droneLocs.uTexDiffuse, 1);

      gl.activeTexture(gl.TEXTURE2);
      gl.bindTexture(gl.TEXTURE_2D, isGhost ? this._whiteTex : pd.texSG);
      gl.uniform1i(this.droneLocs.uTexSpecGloss, 2);

      gl.activeTexture(gl.TEXTURE3);
      gl.bindTexture(gl.TEXTURE_2D, isGhost ? this._whiteTex : pd.texNorm);
      gl.uniform1i(this.droneLocs.uTexNormal, 3);

      gl.activeTexture(gl.TEXTURE4);
      gl.bindTexture(gl.TEXTURE_2D, isGhost ? this._whiteTex : pd.texAO);
      gl.uniform1i(this.droneLocs.uTexAO, 4);

      gl.bindVertexArray(pd.vao);
      gl.uniformMatrix4fv(this.droneLocs.uModel, false, bodyM);
      gl.drawElements(gl.TRIANGLES, pd.groups[0].count, gl.UNSIGNED_INT, pd.groups[0].firstIndex * 4);

      for (let i = 0; i < 4; i++) {
        const [hx, hy] = pd.hubs[i];
        let rm = mat4Multiply(bodyM, mat4Translate(hx, hy, 0));
        rm = mat4Multiply(rm, mat4RotateZ(this._propAngles[i]));
        gl.uniformMatrix4fv(this.droneLocs.uModel, false, rm);
        gl.drawElements(gl.TRIANGLES, pd.groups[i + 1].count, gl.UNSIGNED_INT, pd.groups[i + 1].firstIndex * 4);
      }
      gl.bindVertexArray(null);
    }

    _drawRotorMotionBlurAndContactShadow(pos, att, scale, rpms) {
      const bodyM = this._buildDroneBodyMatrix(pos, att, scale);
      const hubs = this.pbrDrone
        ? this.pbrDrone.hubs
        : [[0.174, 0.205, 0.045], [0.174, -0.205, 0.045], [-0.174, -0.205, 0.045], [-0.174, 0.205, 0.045]];

      const avgRpm = (rpms[0] + rpms[1] + rpms[2] + rpms[3]) * 0.25;
      const blurAlpha = clamp((avgRpm - 2200) / 4500, 0.0, 0.85);
      if (blurAlpha > 0.02) {
        for (let i = 0; i < 4; i++) {
          const [hx, hy, hz] = hubs[i];
          const pm = mat4Multiply(bodyM, mat4Translate(hx, hy, hz));
          this._drawWorldMesh(this.propBlurMesh, pm, blurAlpha);
        }
      }

      // Soft ground contact shadow directly beneath the drone when near ground/helipad
      const hAboveGround = pos.z - terrainHeight(pos.x, pos.y);
      if (hAboveGround > -0.2 && hAboveGround < 8.5) {
        const fade = clamp(1.0 - hAboveGround / 8.5, 0.0, 1.0);
        const rad = (0.34 + hAboveGround * 0.05) * scale;
        const shadowZ = terrainHeight(pos.x, pos.y) + 0.065;
        const cm = mat4Multiply(mat4Translate(pos.x, pos.y, shadowZ), mat4Scale(rad, rad, 1.0));
        this._drawWorldMesh(this.contactShadowMesh, cm, fade);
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

    _drawNySceneBatches(batches, vp, lightVP, eye, sunDir, timeSec, shadowRadius) {
      const gl = this.gl;
      const ny = this.nyScene;
      if (!ny || !batches || batches.length === 0) return;

      const L = this.scenePbrLocs;
      gl.useProgram(this.scenePbrProg);
      gl.uniformMatrix4fv(L.uViewProj, false, vp);
      gl.uniformMatrix4fv(L.uLightVP, false, lightVP);
      gl.uniform3f(L.uEyePos, eye.x, eye.y, eye.z);
      gl.uniform3fv(L.uSunDir, sunDir);
      gl.uniform1f(L.uTime, timeSec);
      gl.uniform1f(L.uShadowRadius, shadowRadius);

      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, this.shadowTex);
      gl.uniform1i(L.uShadowMap, 0);
      gl.uniform1i(L.uTexBase, 1);
      gl.uniform1i(L.uTexMR, 2);
      gl.uniform1i(L.uTexNormal, 3);

      gl.bindVertexArray(ny.vao);
      for (let i = 0; i < batches.length; i++) {
        const b = batches[i];
        if (outsideFrustum(b.bounds, this._viewPlanes)) continue;
        gl.activeTexture(gl.TEXTURE1);
        gl.bindTexture(gl.TEXTURE_2D, b.bcTex >= 0 ? ny.textures[b.bcTex] : this._whiteTex);
        gl.activeTexture(gl.TEXTURE2);
        gl.bindTexture(gl.TEXTURE_2D, b.mrTex >= 0 ? ny.textures[b.mrTex] : this._whiteTex);
        gl.activeTexture(gl.TEXTURE3);
        gl.bindTexture(gl.TEXTURE_2D, b.nmTex >= 0 ? ny.textures[b.nmTex] : this._whiteTex);

        gl.uniform1i(L.uHasBaseTex, b.bcTex >= 0 ? 1 : 0);
        gl.uniform1i(L.uHasMRTex, b.mrTex >= 0 ? 1 : 0);
        gl.uniform1i(L.uHasNormalTex, b.nmTex >= 0 ? 1 : 0);
        gl.uniform1i(L.uRenderPass, b.pass);
        gl.uniform1i(L.uRefineryFinish, b.name.startsWith("Refinery/") ? 1 : 0);
        gl.uniform4fv(L.uBaseColorFactor, b.baseColorFactor);
        gl.uniform2f(L.uMetallicRoughness, b.metallic, b.roughness);
        gl.uniform1f(L.uAlphaCutoff, b.alphaCutoff);
        gl.uniform2fv(L.uNmScale, b.nmScale);
        gl.uniform2fv(L.uNmOff, b.nmOff);
        gl.uniform1f(L.uNmRot, b.nmRot);

        gl.drawElements(gl.TRIANGLES, b.count, gl.UNSIGNED_INT, b.firstIndex * 4);
      }
      gl.bindVertexArray(null);
    }

    async missionPhoto(capture) {
      if (!this.nyScene || this.gl.isContextLost()) throw new Error("Waiting for the 3D scene");
      const photo = document.createElement("canvas");
      photo.width = 1280;
      photo.height = 800;
      // Copy synchronously before WebGL presents or clears the drawing buffer.
      this._renderFrame(capture.time_s, 0, capture.position);
      photo.getContext("2d").drawImage(this.canvas, 0, 0);
      return new Promise((resolve, reject) => photo.toBlob(
        blob => blob ? resolve(blob) : reject(new Error("PNG encoding failed")), "image/png"));
    }

    _renderFrame(timeSec, dt, photoEye = null) {
      const gl = this.gl;
      if (!gl || (!photoEye && (!this.canvas.clientWidth || !this.canvas.clientHeight))) return;

      // Keep a full-HD drawing budget on high-density monitors. CSS and the HUD
      // retain native display resolution; only the WebGL framebuffer is bounded.
      const pixelRatioBudget = Math.sqrt(2073600 / (this.canvas.clientWidth * this.canvas.clientHeight));
      // Adjust only after a sustained trend, and ignore background-tab throttling.
      if (document.visibilityState === "visible" && dt > 0) {
        this._frameTimeSum += dt;
        if (++this._frameTimeCount >= 36) {
          const mean = this._frameTimeSum / this._frameTimeCount;
          if (mean > 0.036) this._renderScale = Math.max(0.75, this._renderScale - 0.125);
          else if (mean < 0.021) this._renderScale = Math.min(1, this._renderScale + 0.125);
          this._frameTimeSum = this._frameTimeCount = 0;
        }
      }
      const dpr = Math.min(window.devicePixelRatio || 1, 2, pixelRatioBudget) * this._renderScale;
      const cw = photoEye ? 1280 : Math.max(300, Math.floor(this.canvas.clientWidth * dpr));
      const ch = photoEye ? 800 : Math.max(200, Math.floor(this.canvas.clientHeight * dpr));
      if (this.canvas.width !== cw || this.canvas.height !== ch) {
        this.canvas.width = cw;
        this.canvas.height = ch;
      }

      if (!photoEye) this._stepSmoothPose(dt);
      const { eye, look, up } = photoEye
        ? {eye: photoEye, look: {...photoEye, z: photoEye.z - 1}, up: {x: 0, y: 1, z: 0}}
        : this.getCameraPose(dt);
      this.currentCam = { eye, look };
      const aspect = cw / ch;
      const proj = mat4Perspective(photoEye ? 1.28 : 0.92, aspect, 0.22, 5200.0);
      const view = mat4LookAt(eye, look, up);
      const vp = mat4Multiply(proj, view);
      this._lastVP = vp;
      this._viewPlanes = frustumPlanes(vp);

      const sunLen = Math.hypot(0.52, -0.44, 0.73);
      const sunDir = [0.52 / sunLen, -0.44 / sunLen, 0.73 / sunLen];

      const awaitingStart = Boolean(this.state && this.state.session_started === false);
      const previewPos = awaitingStart ? this._getActiveStartPreview() : null;
      const l = this.state && this.state.latest;
      const rpms = awaitingStart
        ? [1800, 1800, 1800, 1800]
        : ((l && l.motor_rpms) || [5200, 5200, 5200, 5200]);
      const spinDirs = [-1, 1, -1, 1];
      for (let i = 0; i < 4; i++) {
        this._propAngles[i] = (this._propAngles[i] + spinDirs[i] * (rpms[i] * 0.0045) * dt * 60) % (Math.PI * 2);
      }

      const showOwnDrone = !photoEye && (awaitingStart
        ? (Boolean(previewPos) && this.cameraMode !== "fpv")
        : (Boolean(l) && this.cameraMode !== "fpv"));
      const ownPos = awaitingStart
        ? previewPos
        : (this._smoothRef || (l && l.p_reference));
      const ownAtt = awaitingStart
        ? { roll_deg: 0, pitch_deg: 0, yaw_deg: (l && l.attitude ? l.attitude.yaw_deg : 35) }
        : (this._smoothAtt || (l && l.attitude));

      let droneScale = 1.0;
      if (ownPos) {
        const dCam = Math.hypot(eye.x - ownPos.x, eye.y - ownPos.y, eye.z - ownPos.z);
        droneScale = dCam <= 14.0 ? 1.0 : clamp(1.0 + (dCam - 14.0) * 0.025, 1.0, 5.2);
      }

      const useNyScene = this.worldId === "ny_i95" && Boolean(this.nyScene);

      // 0. Real-Time Directional Sun Shadow-Map Pass (2048x2048)
      const closeFocus = (this.cameraMode === "chase" || this.cameraMode === "inspect" || this.cameraMode === "fpv") && ownPos;
      const focusPt = closeFocus
        ? { x: ownPos.x, y: ownPos.y, z: ownPos.z }
        : { x: look.x, y: look.y, z: Math.max(terrainHeight(look.x, look.y), look.z) };
      const shadowHalf = closeFocus ? (useNyScene ? 95.0 : 75.0) : (useNyScene ? 310.0 : 230.0);
      const shadowRadius = closeFocus ? (1.35 / this.shadowSize) : (1.85 / this.shadowSize);
      const texelWorld = (shadowHalf * 2.0) / this.shadowSize;
      const snapX = Math.round(focusPt.x / texelWorld) * texelWorld;
      const snapY = Math.round(focusPt.y / texelWorld) * texelWorld;
      const snapZ = Math.round(focusPt.z / 8.0) * 8.0;
      const lightEye = {
        x: snapX + sunDir[0] * 420.0,
        y: snapY + sunDir[1] * 420.0,
        z: snapZ + sunDir[2] * 420.0,
      };
      const lightView = mat4LookAt(lightEye, { x: snapX, y: snapY, z: snapZ }, { x: 0, y: 0, z: 1 });
      const lightProj = mat4Ortho(-shadowHalf, shadowHalf, -shadowHalf, shadowHalf, 20.0, 860.0);
      const lightVP = mat4Multiply(lightProj, lightView);

      const ident = mat4Identity();
      const staticShadowKey = useNyScene && !showOwnDrone
        ? [snapX,snapY,snapZ,shadowHalf,this._builtSiteKey].join("|") : null;
      if (!staticShadowKey || staticShadowKey !== this._staticShadowKey || this._shadowScene !== this.nyScene) {
        this._staticShadowKey = staticShadowKey;
        this._shadowScene = this.nyScene;
        const lightPlanes = frustumPlanes(lightVP);
        gl.bindFramebuffer(gl.FRAMEBUFFER, this.shadowFbo);
        gl.viewport(0, 0, this.shadowSize, this.shadowSize);
        gl.enable(gl.DEPTH_TEST);
        gl.depthMask(true);
        gl.disable(gl.BLEND);
        gl.clear(gl.DEPTH_BUFFER_BIT);
        gl.useProgram(this.shadowProg);
        gl.uniformMatrix4fv(this.shadowLocs.uLightVP, false, lightVP);
        gl.uniform1i(this.shadowLocs.uTexBase, 1);
        gl.activeTexture(gl.TEXTURE1);
        gl.bindTexture(gl.TEXTURE_2D, this._whiteTex);
        gl.uniform1i(this.shadowLocs.uUseAlphaCut, 0);

        if (useNyScene) {
          const ny = this.nyScene;
          gl.uniformMatrix4fv(this.shadowLocs.uModel, false, ident);
          gl.bindVertexArray(ny.vao);
          for (let i = 0; i < ny.shadowBatches.length; i++) {
            const b = ny.shadowBatches[i];
            if (outsideFrustum(b.bounds, lightPlanes)) continue;
            if (b.pass === 1 && b.bcTex >= 0) {
              gl.uniform1i(this.shadowLocs.uUseAlphaCut, 1);
              gl.activeTexture(gl.TEXTURE1);
              gl.bindTexture(gl.TEXTURE_2D, ny.textures[b.bcTex]);
            } else {
              gl.uniform1i(this.shadowLocs.uUseAlphaCut, 0);
            }
            gl.drawElements(gl.TRIANGLES, b.count, gl.UNSIGNED_INT, b.firstIndex * 4);
          }
          gl.uniform1i(this.shadowLocs.uUseAlphaCut, 0);
          gl.bindVertexArray(null);
        } else {
          if (this.cityMesh) this._drawShadowWorldMesh(this.cityMesh, ident);
          if (this.cityDetailMesh) this._drawShadowWorldMesh(this.cityDetailMesh, ident);
          if (this.treeMesh) this._drawShadowWorldMesh(this.treeMesh, ident);
          if (this.radarMesh && this._radarPos) {
            const rm = mat4Multiply(mat4Translate(this._radarPos.x, this._radarPos.y, this._radarPos.z + 2.8), mat4RotateZ(timeSec * 1.4));
            this._drawShadowWorldMesh(this.radarMesh, rm);
          }
        }
        if (this.buildingsMesh) this._drawShadowWorldMesh(this.buildingsMesh, ident);
        if (showOwnDrone && ownPos && ownAtt) {
          this._drawDroneShadow(ownPos, ownAtt, droneScale);
        }
        gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      }

      // 1. Sky Dome Fullscreen Pass
      gl.viewport(0, 0, cw, ch);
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

      // 2. Opaque Shadow-Mapped 3D World Pass
      gl.enable(gl.DEPTH_TEST);
      gl.depthMask(true);
      gl.clear(gl.DEPTH_BUFFER_BIT);
      gl.disable(gl.BLEND);

      if (useNyScene) {
        const ny = this.nyScene;
        this._drawNySceneBatches(ny.opaqueBatches, vp, lightVP, eye, sunDir, timeSec, shadowRadius);
        if (ny.cutoutBatches.length > 0) {
          gl.enable(gl.SAMPLE_ALPHA_TO_COVERAGE);
          this._drawNySceneBatches(ny.cutoutBatches, vp, lightVP, eye, sunDir, timeSec, shadowRadius);
          gl.disable(gl.SAMPLE_ALPHA_TO_COVERAGE);
        }
        if (ny.waterBatches.length > 0) {
          this._drawNySceneBatches(ny.waterBatches, vp, lightVP, eye, sunDir, timeSec, shadowRadius);
        }
        if (photoEye) {
          // The camera records only the simulated world, without pilot markers.
          this._staticShadowKey = null;
          return;
        }
        // Composite the local compound over the bundled city.
        gl.useProgram(this.worldProg);
        gl.uniformMatrix4fv(this.worldLocs.uViewProj, false, vp);
        gl.uniformMatrix4fv(this.worldLocs.uLightVP, false, lightVP);
        gl.uniform3f(this.worldLocs.uEyePos, eye.x, eye.y, eye.z);
        gl.uniform3fv(this.worldLocs.uSunDir, sunDir);
        gl.uniform1f(this.worldLocs.uTime, timeSec);
        gl.uniform1f(this.worldLocs.uShadowRadius, shadowRadius);
        gl.activeTexture(gl.TEXTURE0);
        gl.bindTexture(gl.TEXTURE_2D, this.shadowTex);
        gl.uniform1i(this.worldLocs.uShadowMap, 0);
        if (this.buildingsMesh) this._drawWorldMesh(this.buildingsMesh, ident);
        if (awaitingStart && previewPos && this.dynStartPinOpaque && this.dynStartPinOpaque.count > 0) {
          this._drawWorldMesh(this.dynStartPinOpaque, ident);
        }
      } else {
        gl.useProgram(this.worldProg);
        gl.uniformMatrix4fv(this.worldLocs.uViewProj, false, vp);
        gl.uniformMatrix4fv(this.worldLocs.uLightVP, false, lightVP);
        gl.uniform3f(this.worldLocs.uEyePos, eye.x, eye.y, eye.z);
        gl.uniform3fv(this.worldLocs.uSunDir, sunDir);
        gl.uniform1f(this.worldLocs.uTime, timeSec);
        gl.uniform1f(this.worldLocs.uShadowRadius, shadowRadius);
        gl.activeTexture(gl.TEXTURE0);
        gl.bindTexture(gl.TEXTURE_2D, this.shadowTex);
        gl.uniform1i(this.worldLocs.uShadowMap, 0);

        this._drawWorldMesh(this.terrainMesh, ident);
        if (this.roadsMesh) this._drawWorldMesh(this.roadsMesh, ident);
        if (this.cityMesh) this._drawWorldMesh(this.cityMesh, ident);
        if (this.cityDetailMesh) this._drawWorldMesh(this.cityDetailMesh, ident);
        if (this.treeMesh) this._drawWorldMesh(this.treeMesh, ident);
        if (this.buildingsMesh) this._drawWorldMesh(this.buildingsMesh, ident);
        if (this.radarMesh && this._radarPos) {
          const rm = mat4Multiply(
            mat4Translate(this._radarPos.x, this._radarPos.y, this._radarPos.z + 2.8),
            mat4RotateZ(timeSec * 1.4)
          );
          this._drawWorldMesh(this.radarMesh, rm);
        }
        if (awaitingStart && previewPos && this.dynStartPinOpaque && this.dynStartPinOpaque.count > 0) {
          this._drawWorldMesh(this.dynStartPinOpaque, ident);
        }
      }

      // 2b. Studio PBR Quadrotor Pass
      if (showOwnDrone && ownPos && ownAtt) {
        this._drawDronePBR(ownPos, ownAtt, droneScale, vp, lightVP, eye, sunDir, shadowRadius, false);
      }

      // 3. Decal, Translucent & Overlay Pass (Highway Markings/Graffiti, Water, Rotor Blur, Contact Shadow, Ghost Drone)
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);

      if (useNyScene && this.nyScene.decalBatches.length > 0) {
        gl.enable(gl.POLYGON_OFFSET_FILL);
        gl.polygonOffset(-1.5, -2.0);
        this._drawNySceneBatches(this.nyScene.decalBatches, vp, lightVP, eye, sunDir, timeSec, shadowRadius);
        gl.disable(gl.POLYGON_OFFSET_FILL);
      }

      gl.useProgram(this.worldProg);
      gl.uniformMatrix4fv(this.worldLocs.uViewProj, false, vp);
      gl.uniformMatrix4fv(this.worldLocs.uLightVP, false, lightVP);
      gl.uniform3f(this.worldLocs.uEyePos, eye.x, eye.y, eye.z);
      gl.uniform3fv(this.worldLocs.uSunDir, sunDir);
      gl.uniform1f(this.worldLocs.uTime, timeSec);
      gl.uniform1f(this.worldLocs.uShadowRadius, shadowRadius);
      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, this.shadowTex);
      gl.uniform1i(this.worldLocs.uShadowMap, 0);

      if (!useNyScene) {
        this._drawWorldMesh(this.waterMesh, ident);
      }
      if (awaitingStart && previewPos && this.dynStartPin && this.dynStartPin.count > 0) {
        this._drawWorldMesh(this.dynStartPin, ident);
      }
      if (showOwnDrone && ownPos && ownAtt) {
        this._drawRotorMotionBlurAndContactShadow(ownPos, ownAtt, droneScale, rpms);
      }
      if (this.showDiagnostics) {
        this._drawWorldMesh(this.dynWaypoints, ident);
        this._drawWorldMesh(this.dynTrail, ident);
      }

      const spoofVisualActive = Boolean(
        !awaitingStart &&
        l &&
        (this.showGhost || (l.attack_active && l.attack_type === "gnss_spoofing")) &&
        l.e_k > 1.8
      );
      if (spoofVisualActive && this.dynSpoofBeam && this.dynSpoofBeam.count > 0) {
        this._drawWorldMesh(this.dynSpoofBeam, ident);
      }

      if (!awaitingStart && this.dynDosEffect && this.dynDosEffect.count > 0) {
        this._drawWorldMesh(this.dynDosEffect, ident);
      }

      if (!awaitingStart && this.dynReplayEffect && this.dynReplayEffect.count > 0) {
        this._drawWorldMesh(this.dynReplayEffect, ident);
      }

      if (!awaitingStart && this.dynUnauthEffect && this.dynUnauthEffect.count > 0) {
        this._drawWorldMesh(this.dynUnauthEffect, ident);
      }

      if (spoofVisualActive) {
        const repDraw = this._smoothRep || l.p_reported;
        const attDraw = this._smoothAtt || l.attitude;
        const dGhost = Math.hypot(eye.x - repDraw.x, eye.y - repDraw.y, eye.z - repDraw.z);
        const gScale = dGhost <= 14.0 ? 1.0 : clamp(1.0 + (dGhost - 14.0) * 0.025, 1.0, 5.2);
        this._drawDronePBR(repDraw, attDraw, gScale, vp, lightVP, eye, sunDir, shadowRadius, true);
      }

      // Phone HIL: render holographic ghost drone at the user's hand-intended position
      // whenever Replay or Unauthorized Command diverges the actual UAV from hand input.
      const phoneHil = this.state && this.state.phone_hil;
      if (
        !awaitingStart &&
        !spoofVisualActive &&
        phoneHil &&
        phoneHil.enabled &&
        phoneHil.intended_pos &&
        phoneHil.intended_divergence_m > 1.8
      ) {
        const iPos = phoneHil.intended_pos;
        const attDraw = this._smoothAtt || (l && l.attitude) || { roll_deg: 0, pitch_deg: 0, yaw_deg: 0 };
        const dGhost = Math.hypot(eye.x - iPos.x, eye.y - iPos.y, eye.z - iPos.z);
        const gScale = dGhost <= 14.0 ? 1.0 : clamp(1.0 + (dGhost - 14.0) * 0.025, 1.0, 5.2);
        this._drawDronePBR(iPos, attDraw, gScale, vp, lightVP, eye, sunDir, shadowRadius, true);
      }

      if (this.geofenceMesh && this.showGeofence) {
        gl.useProgram(this.worldProg);
        this._drawWorldMesh(this.geofenceMesh, ident);
      }

      gl.depthMask(true);
      gl.disable(gl.BLEND);
    }
  }

  Viewport3D.ORIGIN = ORIGIN;
  Viewport3D.METERS_PER_DEGREE = METERS_PER_DEGREE;
  Viewport3D.toGeographic = toGeographic;
  Viewport3D.toLocal = toLocal;
  Viewport3D.terrainHeight = terrainHeight;
  Viewport3D.roadDistance = roadDistance;
  Viewport3D.WATER_LEVEL = WATER_LEVEL;
  window.Viewport3D = Viewport3D;
})();
