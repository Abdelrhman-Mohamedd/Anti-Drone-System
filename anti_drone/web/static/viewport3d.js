/* Offline WebGL 2.0 Port Said Geographic Flight Environment & Shrouded Quadrotor Engine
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

  // Shared ENU frame: x east, y north, z up. The physics ground is z=0.
  // Exact origin and scale match anti_drone/geography.py and /assets/port-said-world.json.
  const ORIGIN = [32.302, 31.265]; // [lon, lat]
  const METERS_PER_DEGREE = 111319.490793;
  let WORLD_DATA = null;
  const WATER_LEVEL = -1.2;

  function toGeographic(x, y) {
    const origin = (WORLD_DATA && Array.isArray(WORLD_DATA.origin) && WORLD_DATA.origin.length >= 2)
      ? WORLD_DATA.origin
      : ORIGIN;
    const cosLat = Math.cos((origin[1] * Math.PI) / 180);
    return {
      lon: origin[0] + x / (METERS_PER_DEGREE * cosLat),
      lat: origin[1] + y / METERS_PER_DEGREE,
    };
  }

  function toLocal(lon, lat) {
    const origin = (WORLD_DATA && Array.isArray(WORLD_DATA.origin) && WORLD_DATA.origin.length >= 2)
      ? WORLD_DATA.origin
      : ORIGIN;
    const cosLat = Math.cos((origin[1] * Math.PI) / 180);
    return {
      x: (lon - origin[0]) * METERS_PER_DEGREE * cosLat,
      y: (lat - origin[1]) * METERS_PER_DEGREE,
    };
  }

  function terrainHeight() { return 0; }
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

  // Ear clipping keeps concave real footprints intact rather than drawing a fan
  // across courtyards. All geographic geometry stays in physical metre units.
  function polygonTriangles(raw) {
    let points = raw.filter((p, i) => i === 0 || Math.hypot(p[0]-raw[i-1][0],p[1]-raw[i-1][1]) > .005);
    if (points.length > 2 && Math.hypot(points[0][0]-points.at(-1)[0], points[0][1]-points.at(-1)[1]) < .005) points.pop();
    const area = points.reduce((a,p,i) => { const q=points[(i+1)%points.length]; return a+p[0]*q[1]-q[0]*p[1]; },0);
    if (area < 0) points.reverse();
    const ids = points.map((_,i)=>i), result=[];
    const cross=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
    let guard=points.length*points.length;
    while(ids.length>3 && guard-- > 0) {
      let found=false;
      for(let i=0;i<ids.length;i++) {
        const ai=ids[(i+ids.length-1)%ids.length],bi=ids[i],ci=ids[(i+1)%ids.length];
        const a=points[ai],b=points[bi],c=points[ci];
        if(cross(a,b,c)<=.00001) continue;
        if(ids.some(j=>j!==ai&&j!==bi&&j!==ci&&cross(a,b,points[j])>=-.00001&&cross(b,c,points[j])>=-.00001&&cross(c,a,points[j])>=-.00001)) continue;
        result.push([a,b,c]); ids.splice(i,1); found=true; break;
      }
      if(!found) break;
    }
    if(ids.length===3) result.push(ids.map(i=>points[i]));
    return {points, triangles:result};
  }
  function addPolygon(mesh, polygon, z, color, material=0) {
    for (const tri of polygonTriangles(polygon).triangles) mesh.addTri(...tri.map(p=>[p[0],p[1],z]),color,material);
  }
  function addStrip(mesh,a,b,width,z,color,material=0) {
    const d=Math.hypot(b[0]-a[0],b[1]-a[1]);
    if(d<.01) return;
    const nx=-(b[1]-a[1])/d*width/2,ny=(b[0]-a[0])/d*width/2;
    mesh.addQuad([a[0]+nx,a[1]+ny,z],[a[0]-nx,a[1]-ny,z],[b[0]-nx,b[1]-ny,z],[b[0]+nx,b[1]+ny,z],color,material);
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
    vec3 zenith = vec3(0.31, 0.57, 0.79);
    vec3 horizon = vec3(0.83, 0.88, 0.89);
    vec3 groundFog = vec3(0.58, 0.68, 0.76);
    vec3 col = z >= 0.0 ? mix(horizon, zenith, pow(z, 0.56)) : mix(horizon, groundFog, clamp(-z * 4.0, 0.0, 1.0));
    float sunDot = max(dot(dir, normalize(uSunDir)), 0.0);
    col += vec3(1.0, 0.95, 0.84) * (pow(sunDot, 320.0) * 1.25 + pow(sunDot, 14.0) * 0.18);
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
    vec3 fogCol = vec3(0.80, 0.86, 0.87);
    float fogFactor = clamp(1.0 - exp(-pow(dist * 0.00095, 1.65)), 0.0, 0.78);

    // Mat 5: Reconstructed coastal facade. Windows align with wall tangent
    // and floor heights; their appearance is illustrative, not surveyed texture.
    if(vMatId>4.5) {
      vec3 N=normalize(vNormal); if(!gl_FrontFacing) N=-N;
      vec2 tangent=normalize(vec2(-N.y,N.x));
      float along=dot(vWorldPos.xy,tangent);
      vec2 panel=vec2(fract(along/3.0),fract(vWorldPos.z/3.05));
      float window=step(.23,panel.x)*step(panel.x,.74)*step(.22,panel.y)*step(panel.y,.72)*step(2.0,vWorldPos.z);
      float frame=step(.18,panel.x)*step(panel.x,.79)*step(.17,panel.y)*step(panel.y,.77)*step(2.0,vWorldPos.z);
      float room=noise(vec2(floor(along/3.0),floor(vWorldPos.z/3.05)));
      vec3 plaster=vColor.rgb*(.94+.08*noise(vWorldPos.xy*.7));
      vec3 glass=mix(vec3(.22,.35,.41),vec3(.44,.57,.62),room);
      vec3 base=mix(plaster,vec3(.70,.70,.64),frame);
      base=mix(base,glass,window);
      float ledge=step(.94,panel.y)*.11;
      float groundAO=mix(0.88,1.0,smoothstep(0.0,3.2,vWorldPos.z));
      base*=(1.0-ledge)*groundAO;
      float diffuse=max(dot(N,sun),0.0);
      vec3 lit=base*(vec3(.45,.50,.54)+vec3(1.0,.95,.84)*diffuse*.68);
      lit+=window*pow(max(dot(normalize(sun+V),N),0.0),36.0)*.18;
      fragColor=vec4(mix(lit,fogCol,fogFactor),vColor.a*uGlobalAlpha);
      return;
    }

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
      float alpha = (vColor.a * scan * vFade + gridX * 0.006) * uGlobalAlpha;
      fragColor = vec4(vColor.rgb * (1.1 + gridX * 0.3), clamp(alpha, 0.008, 0.09));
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
      vec3 deepWater = vec3(0.06, 0.22, 0.36);
      vec3 shallowWater = vec3(0.14, 0.41, 0.51);
      vec3 skyRefl = vec3(0.64, 0.78, 0.89);
      vec3 waterCol = mix(shallowWater, deepWater, clamp(depth / 5.5, 0.0, 1.0));
      waterCol = mix(waterCol, skyRefl, clamp(0.20 + 0.66 * fresnel, 0.0, 0.86));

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

    // Mat 1: Ground/concrete. Flat ground agrees with the physics model.
    if (vMatId > 0.5) {
      float fine=noise(vWorldPos.xy*2.8), broad=noise(vWorldPos.xy*.05);
      float joint=max(step(.988,fract(vWorldPos.x*.11)),step(.988,fract(vWorldPos.y*.11)));
      vec3 base=vColor.rgb*(.94+.07*fine+.04*broad)-joint*.018;
      float diff=max(dot(normalize(vNormal),sun),0.0);
      vec3 lit=base*(vec3(.49,.53,.54)+vec3(1.0,.96,.85)*diff*.59);
      fragColor=vec4(mix(lit,fogCol,fogFactor),1.0);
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
      this.showGeofence = false;
      this.showGhost = false;
      this.showDiagnostics = false;
      this.wpPlaceMode = false;

      // Orbit / Free camera parameters (default to clean panoramic Port Said view)
      this.yaw = -2.2;
      this.pitch = 0.52;
      this.dist = 240.0;
      this.chaseDist = 3.0;
      this.target = { x: 0, y: 0, z: 12 };
      this.freeEye = { x: -145, y: -108, z: 34 };
      this.freeYaw = 0.62;
      this.freePitch = -0.18;

      // Pre-start launch preview state
      this._startPreview = null;
      this._preStartTarget = { target: { x: 0, y: 0, z: 12 }, dist: 240.0, pitch: 0.52, yaw: -2.2 };
      this._preStartCamInit = false;
      this._preStartUserMoved = false;
      this._lastBackendStartKey = "";
      this._lastSessionStarted = undefined;
      this._lastStartPinKey = "";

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
      this._buildStreetLandscape();
      this._loadGeographicWorld();
      this._buildShroudedDrone();
      this.dynTrail = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
      this.dynWaypoints = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
      this.dynStartPin = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
      this.dynStartPinOpaque = this._uploadMesh(new Float32Array(0), gl.DYNAMIC_DRAW);
    }

    _disposeMesh(mesh) {
      if (!mesh) return;
      this.gl.deleteBuffer(mesh.vbo); this.gl.deleteVertexArray(mesh.vao);
    }

    async _loadGeographicWorld() {
      try {
        const response = await fetch("/assets/port-said-world.json");
        if (!response.ok) throw new Error("Geographic extract unavailable");
        const world = await response.json();
        if (world.version !== 1 || !world.buildings?.length || !world.roads?.length) throw new Error("Invalid geographic extract");
        this.world = WORLD_DATA = world;
        this._buildTerrainAndWater();
        this._buildGeographicCity();
        this._buildStreetLandscape();
        this.canvas.dataset.worldReady = "true";
        this.canvas.dataset.buildings = world.buildings.length;
        this.canvas.dispatchEvent(new CustomEvent("geographyready", {detail:world}));
      } catch(error) {
        this.canvas.dataset.worldReady = "error";
        console.error("Port Said world:", error.message);
      }
    }

    _buildTerrainAndWater() {
      const terrain=new MeshBuilder(), water=new MeshBuilder();
      const coast=this.world?.coastline?.find(c=>c.length>2 && c[0][0]>c.at(-1)[0]);
      if(coast) {
        const land=[...coast,[coast.at(-1)[0],-900],[coast[0][0],-900],coast[0]];
        addPolygon(terrain,land,0,[.70,.68,.60,1],1);
        for(const area of this.world.water) addPolygon(water,area.polygon,WATER_LEVEL,[8,0,0,.97],2);
        // A low masonry seawall follows the actual extracted shoreline.
        for(let i=1;i<coast.length;i++) {
          addStrip(terrain,coast[i-1],coast[i],3.4,.18,[.75,.72,.64,1]);
          addStrip(terrain,coast[i-1],coast[i],1.1,.54,[.87,.84,.74,1]);
        }
      } else {
        terrain.addQuad([-900,-900,0],[900,-900,0],[900,2300,0],[-900,2300,0],[.70,.68,.60,1],1);
      }
      // The compound is deliberately fictional; the surrounding street network
      // and building footprint positions come from the same offline OSM asset.
      terrain.addQuad([-59,-59,.014],[59,-59,.014],[59,59,.014],[-59,59,.014],[.66,.67,.65,1],1);
      this._disposeMesh(this.terrainMesh); this._disposeMesh(this.waterMesh);
      this.terrainMesh=this._uploadMesh(terrain); this.waterMesh=this._uploadMesh(water);
    }

    _buildGeographicCity() {
      const city=new MeshBuilder(), roads=new MeshBuilder(), details=new MeshBuilder();
      const palette=[[.77,.72,.62],[.72,.70,.64],[.84,.78,.66],[.70,.73,.73],[.78,.66,.55],[.81,.80,.73]];
      for(const area of this.world.landuse) {
        const green=["grass","park","garden","recreation_ground"].includes(area.kind);
        if(green) addPolygon(roads,area.polygon,.018,[.38,.48,.32,1]);
      }
      for(const road of this.world.roads) {
        const walk=["footway","pedestrian","path","steps","cycleway"].includes(road.kind);
        for(let i=1;i<road.points.length;i++) {
          const a=road.points[i-1],b=road.points[i];
          addStrip(roads,a,b,road.width+2.8,.028,[.75,.73,.66,1]);
          addStrip(roads,a,b,road.width,.042,walk?[.68,.65,.57,1]:[.28,.30,.31,1]);
          const len=Math.hypot(b[0]-a[0],b[1]-a[1]);
          if(!walk && road.width>=9 && len>8) {
            const dx=(b[0]-a[0])/len,dy=(b[1]-a[1])/len;
            for(let d=3;d<len-2;d+=10) addStrip(roads,[a[0]+dx*d,a[1]+dy*d],[a[0]+dx*Math.min(d+3.8,len),a[1]+dy*Math.min(d+3.8,len)],.15,.058,[.91,.88,.72,1]);
          }
        }
      }
      for(const b of this.world.buildings) {
        const geo=polygonTriangles(b.polygon),h=b.height;
        const seed=Number(b.id)||1, color=palette[seed%palette.length];
        const xs=geo.points.map(p=>p[0]),ys=geo.points.map(p=>p[1]);
        const xmin=Math.min(...xs),xmax=Math.max(...xs),ymin=Math.min(...ys),ymax=Math.max(...ys);
        for(let i=0;i<geo.points.length;i++) {
          const a=geo.points[i], c=geo.points[(i+1)%geo.points.length];
          city.addQuad([a[0],a[1],0],[c[0],c[1],0],[c[0],c[1],h],[a[0],a[1],h],[...color,1],5);
          // Pale roof cornice retains each true footprint edge.
          addStrip(details,a,c,.26,h+.08,[.86,.84,.78,1]);
        }
        for(const tri of geo.triangles) city.addTri(...tri.map(p=>[p[0],p[1],h]),[.58,.58,.54,1]);
        // Rooftop services are explicitly illustrative, never extra collision
        // geometry: they remain below the displayed/safety roof envelope.
        const cx=(xmin+xmax)/2,cy=(ymin+ymax)/2;
        if(xmax-xmin>8 && ymax-ymin>8 && geo.triangles.length) {
          details.addBox(cx-1.2,cx+1.2,cy-1.1,cy+1.1,h-.8,h+.12,[.73,.74,.70,1]);
          if(seed%3===0) details.addBox(cx+1.8,cx+4.8,cy-1,cy+1,h-.05,h+.1,[.19,.26,.30,1]);
        }
      }
      this._disposeMesh(this.cityMesh);this._disposeMesh(this.roadsMesh);this._disposeMesh(this.cityDetailMesh);
      this.cityMesh=this._uploadMesh(city);this.roadsMesh=this._uploadMesh(roads);this.cityDetailMesh=this._uploadMesh(details);
    }

    _buildStreetLandscape() {
      const trees=new MeshBuilder();
      const world=this.world;
      if(world) {
        let serial=0;
        for(const road of world.roads) {
          if(road.width<9) continue;
          for(let i=1;i<road.points.length;i++) {
            const a=road.points[i-1],b=road.points[i],length=Math.hypot(b[0]-a[0],b[1]-a[1]);
            const dx=(b[0]-a[0])/(length||1),dy=(b[1]-a[1])/(length||1);
            for(let d=20;d<length;d+=65) {
              const side=serial++%2?1:-1;
              const x=a[0]+dx*d-dy*(road.width/2+1)*side,y=a[1]+dy*d+dx*(road.width/2+1)*side;
              if(Math.abs(x)<61&&Math.abs(y)<61) continue;
              // Slim date palms belong to this coast, rather than alpine pines.
              const h=6+(serial%4)*.35;
              trees.addCylinder(x,y,0,h,.19,.12,7,[.42,.34,.23,1],0,false);
              for(let f=0;f<7;f++) {
                const ang=f*Math.PI*2/7,xx=Math.cos(ang),yy=Math.sin(ang),px=-yy*.40,py=xx*.40;
                trees.addQuad([x,y,h+.35],[x+xx*1.7+px,y+yy*1.7+py,h+.1],[x+xx*3.1,y+yy*3.1,h-.9],[x+xx*1.7-px,y+yy*1.7-py,h+.1],[.27,.40,.24,1]);
              }
              // Simple street lighting at meaningful metre scale.
              if(serial%2===0) {
                trees.addCylinder(x+2,y,0,7,.055,.04,5,[.37,.41,.41,1],0,false);
                trees.addBox(x+1.7,x+2.6,y-.14,y+.14,6.9,7.05,[.76,.78,.74,1]);
              }
            }
          }
        }
      }
      this._disposeMesh(this.treeMesh); this.treeMesh=this._uploadMesh(trees);
    }

    _buildShroudedDrone() {
      // Shrouded 4-duct AR.Drone-style quadrotor matching the reference image!
      // Local drone body frame: +X = Forward, +Y = Left, +Z = Up (base scale ~ 1.0m radius)
      const body = new MeshBuilder();
      const ghost = new MeshBuilder();

      const buildInto = (mb, cBody, cCanopy, cOuterDuct, cInnerDuct, cRim, alpha) => {
        // Sleek central fuselage pod
        mb.addCylinder(0, 0, -0.10, 0.14, 0.30, 0.22, 32, [...cBody, alpha], 0.0, true);
        mb.addBox(-0.68, 0.72, -0.22, 0.22, -0.09, 0.11, [...cBody, alpha], 0.0, true);
        mb.addBox(-0.35, 0.58, -0.15, 0.15, 0.11, 0.21, [...cCanopy, alpha], 0.0, true);
        // Rear orientation light and a forward-facing camera housing.
        mb.addBox(-0.71, -0.64, -0.11, 0.11, -0.04, 0.08, [0.10, 0.75, 0.62, alpha], 2.0, true);
        mb.addBox(0.60, 0.82, -0.14, 0.14, -0.23, -0.02, [0.06, 0.09, 0.12, alpha], 0.0, true);
        mb.addBox(0.82, 0.84, -0.08, 0.08, -0.18, -0.06, [0.10, 0.27, 0.35, alpha], 0.0, true);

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
          mb.addRingDuct(hx, hy, -0.11, 0.13, 0.54, 0.63, 48, [...cOuterDuct, alpha], [...cInnerDuct, alpha], [...cRim, alpha]);
          mb.addCylinder(hx, hy, -0.25, -0.10, 0.06, 0.06, 12, [0.09, 0.13, 0.16, alpha], 0.0, true);
        }
      };

      buildInto(
        body,
        [0.24, 0.30, 0.35],
        [0.88, 0.92, 0.94],
        [0.78, 0.85, 0.88],
        [0.13, 0.18, 0.21],
        [0.42, 0.74, 0.70],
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
      this.propWhiteMesh = makePropBlades([0.17, 0.22, 0.25]);
      this.propRedMesh = makePropBlades([0.13, 0.31, 0.30]);
      this.propDiscWhiteMesh = makePropDisc([0.90, 0.94, 1.0]);
      this.propDiscRedMesh = makePropDisc([0.95, 0.28, 0.24]);
    }

    _ensureSiteMeshes(site, safety) {
      const bSig = (site.buildings || []).map((b) => [b.name, b.x_min, b.x_max, b.y_min, b.y_max, b.height]);
      const key = JSON.stringify([
        site.protected_half_size,
        site.protected_max_alt,
        site.outer_half_size,
        safety ? safety.max_alt : null,
        bSig,
      ]);
      if (this._builtSiteKey === key) return;
      this._builtSiteKey = key;

      const bMesh = new MeshBuilder();
      // Courtyard Helipad at (0, 0, 0.06) — clean matte aviation concrete & emerald ring
      bMesh.addCylinder(0, 0, 0.02, 0.10, 5.2, 5.2, 24, [0.24, 0.28, 0.32, 1.0], 0.0, true);
      bMesh.addRingDuct(0, 0, 0.08, 0.13, 4.1, 4.6, 24, [0.16, 0.56, 0.41, 1], [0.16, 0.56, 0.41, 1], [0.20, 0.64, 0.47, 1]);
      bMesh.addBox(-1.6, -1.0, -2.0, 2.0, 0.10, 0.14, [0.91, 0.93, 0.94, 1], 0.0);
      bMesh.addBox(1.0, 1.6, -2.0, 2.0, 0.10, 0.14, [0.91, 0.93, 0.94, 1], 0.0);
      bMesh.addBox(-1.6, 1.6, -0.35, 0.35, 0.10, 0.14, [0.91, 0.93, 0.94, 1], 0.0);

      // Virtual training facility: exact backend collision boxes, plausible
      // coastal research/warehouse architecture rather than a nuclear plant.
      this._radarPos = null;
      for (const b of site.buildings) {
        const cx = (b.x_min + b.x_max) / 2, cy = (b.y_min + b.y_max) / 2;
        bMesh.addBox(b.x_min, b.x_max, b.y_min, b.y_max, 0, b.height, [0.74, 0.76, 0.73, 1], 5);
        bMesh.addBox(b.x_min - 0.15, b.x_max + 0.15, b.y_min - 0.15, b.y_max + 0.15, b.height - 0.15, b.height, [0.43, 0.49, 0.50, 1]);
        // Solar arrays sit within the roof/collision height envelope.
        for (let x = b.x_min + 2; x < b.x_max - 3; x += 4.6) {
          bMesh.addBox(x, x + 3.8, b.y_min + 2, b.y_max - 2, b.height - 0.04, b.height + 0.015, [0.17, 0.27, 0.34, 1]);
        }
        if (b.name && b.name.includes("Control")) {
          this._radarPos = { x: cx, y: cy, z: b.height - 3.0 };
          bMesh.addCylinder(cx, cy, b.height - 2.8, b.height - 0.2, 0.28, 0.22, 8, [0.55, 0.60, 0.60, 1], 0, true);
        }
      }
      this._disposeMesh(this.buildingsMesh);
      this.buildingsMesh = this._uploadMesh(bMesh);

      // Rotating radar dish mesh (matte aviation housing, no arcade glow)
      const rMesh = new MeshBuilder();
      rMesh.addBox(-2.4, 2.4, -0.35, 0.35, 0.0, 1.4, [0.85, 0.89, 0.92, 1], 0.0, true);
      rMesh.addBox(-0.3, 0.3, 0.0, 1.4, 0.5, 0.9, [0.34, 0.48, 0.54, 1], 0.0, true);
      this._disposeMesh(this.radarMesh);
      this.radarMesh = this._uploadMesh(rMesh);

      // Opt-in Geofence Volume (OFF by default; shown only when user enables geofence overlay)
      const gMesh = new MeshBuilder();
      const ph = site.protected_half_size;
      const pz = site.protected_max_alt;
      const wallCol = [0.86, 0.36, 0.28, 0.055];
      gMesh.addQuad([-ph, -ph, 0], [ph, -ph, 0], [ph, -ph, pz], [-ph, -ph, pz], wallCol, 3.0);
      gMesh.addQuad([ph, ph, 0], [-ph, ph, 0], [-ph, ph, pz], [ph, ph, pz], wallCol, 3.0);
      gMesh.addQuad([ph, -ph, 0], [ph, ph, 0], [ph, ph, pz], [ph, -ph, pz], wallCol, 3.0);
      gMesh.addQuad([-ph, ph, 0], [-ph, -ph, 0], [-ph, -ph, pz], [-ph, ph, pz], wallCol, 3.0);
      const edgeCol = [0.88, 0.42, 0.30, 0.36];
      for (const [cx, cy] of [[-ph, -ph], [ph, -ph], [ph, ph], [-ph, ph]]) {
        gMesh.addBox(cx - 0.10, cx + 0.10, cy - 0.10, cy + 0.10, 0, pz, edgeCol, 4.0);
      }
      const oh = site.outer_half_size;
      const cya = [0.28, 0.62, 0.74, 0.45];
      gMesh.addBox(-oh, oh, -oh - 0.4, -oh + 0.4, safety.max_alt - 0.5, safety.max_alt, cya, 4.0);
      gMesh.addBox(-oh, oh, oh - 0.4, oh + 0.4, safety.max_alt - 0.5, safety.max_alt, cya, 4.0);
      gMesh.addBox(-oh - 0.4, -oh + 0.4, -oh, oh, safety.max_alt - 0.5, safety.max_alt, cya, 4.0);
      gMesh.addBox(oh - 0.4, oh + 0.4, -oh, oh, safety.max_alt - 0.5, safety.max_alt, cya, 4.0);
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
        const gz = 0.08;
        // Ground launch pad ring: crisp architectural slate outer collar, emerald inner ring, white center dot
        opaque.addRingDuct(x, y, gz, gz + 0.09, 2.35, 2.75, 32, [0.18, 0.24, 0.28, 1.0], [0.18, 0.24, 0.28, 1.0], [0.24, 0.30, 0.34, 1.0]);
        opaque.addRingDuct(x, y, gz + 0.03, gz + 0.13, 1.65, 2.05, 32, [0.11, 0.58, 0.43, 1.0], [0.11, 0.58, 0.43, 1.0], [0.14, 0.68, 0.50, 1.0]);
        opaque.addCylinder(x, y, gz + 0.02, gz + 0.14, 0.45, 0.45, 20, [0.95, 0.97, 0.98, 1.0], 0.0, true);

        // Minimal vertical survey stem & subtle altitude launch halo at planned takeoff height z
        if (z > gz + 0.6) {
          const stemTop = Math.max(gz + 0.3, z - 0.35);
          const stemCol = [0.85, 0.94, 0.91, 0.38];
          trans.addQuad([x - 0.04, y, gz + 0.14], [x + 0.04, y, gz + 0.14], [x + 0.04, y, stemTop], [x - 0.04, y, stemTop], stemCol, 4.0);
          trans.addQuad([x, y - 0.04, gz + 0.14], [x, y + 0.04, gz + 0.14], [x, y + 0.04, stemTop], [x, y - 0.04, stemTop], stemCol, 4.0);

          const haloCol = [0.16, 0.66, 0.48, 0.58];
          const segs = 28;
          const rIn = 1.05, rOut = 1.24;
          for (let i = 0; i < segs; i++) {
            const a0 = (i / segs) * Math.PI * 2;
            const a1 = ((i + 1) / segs) * Math.PI * 2;
            const c0 = Math.cos(a0), s0 = Math.sin(a0);
            const c1 = Math.cos(a1), s1 = Math.sin(a1);
            trans.addQuad(
              [x + c0 * rIn, y + s0 * rIn, z],
              [x + c0 * rOut, y + s0 * rOut, z],
              [x + c1 * rOut, y + s1 * rOut, z],
              [x + c1 * rIn, y + s1 * rIn, z],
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
        this._preStartTarget = { target: { x: 0, y: 0, z: 12 }, dist: 240.0, pitch: 0.52, yaw: -2.2 };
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
        target: { x, y, z: Math.max(4.0, z * 0.55) },
        dist: clamp(36.0 + z * 1.45, 42.0, 96.0),
        pitch: 0.44,
        yaw: -2.15,
      };
      this._updateStartPinMesh(this._startPreview);
    }

    toGeographic(x, y) {
      return toGeographic(x, y);
    }

    toLocal(lon, lat) {
      return toLocal(lon, lat);
    }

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
      const trailKey = `${hist.length}:${latestT}:${state.latest ? state.latest.e_k.toFixed(1) : 0}:${this.showGhost}`;

      if (trailKey !== this._lastTrailKey) {
        this._lastTrailKey = trailKey;
        const tm = new MeshBuilder();

        // 1. Clean 3D Ribbon Trail behind drone (rendered only when user opts into trails)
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
            tm.addQuad(
              [a.x - nx, a.y - ny, a.z],
              [a.x + nx, a.y + ny, a.z],
              [b.x + nx, b.y + ny, b.z],
              [b.x - nx, b.y - ny, b.z],
              pCol, 4.0
            );
            tm.addQuad(
              [a.x, a.y, a.z - 0.035], [a.x, a.y, a.z + 0.035],
              [b.x, b.y, b.z + 0.035], [b.x, b.y, b.z - 0.035],
              [0.14, 0.54, 0.45, 0.36], 4.0
            );
          }

          // Dashed Coral-Red Spoofed/Reported Trail when diverging
          for (let i = 2; i < hist.length; i += 2) {
            if (hist[i].e_k < 2.2) continue;
            const a = hist[i - 1].p_reported;
            const b = hist[i].p_reported;
            const dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
            const dl = Math.hypot(dx, dy);
            if (Math.hypot(dx, dy, dz) < 0.02) continue;
            const nx = dl >= 0.02 ? (-dy / dl) * 0.07 : 0.07;
            const ny = dl >= 0.02 ? (dx / dl) * 0.07 : 0.0;
            tm.addQuad(
              [a.x - nx, a.y - ny, a.z], [a.x + nx, a.y + ny, a.z],
              [b.x + nx, b.y + ny, b.z], [b.x - nx, b.y - ny, b.z],
              [0.88, 0.32, 0.28, 0.78], 4.0
            );
          }
        }

        // Amber e(k) tether between real drone and reported ghost drone (only when ghost enabled)
        if (state.latest && state.latest.e_k > 2.5 && this.showGhost) {
          const r = state.latest.p_reference, p = state.latest.p_reported;
          tm.addQuad(
            [r.x, r.y, r.z - 0.14], [r.x, r.y, r.z + 0.14],
            [p.x, p.y, p.z + 0.14], [p.x, p.y, p.z - 0.14],
            [0.92, 0.74, 0.22, 0.80], 4.0
          );
        }

        gl.bindBuffer(gl.ARRAY_BUFFER, this.dynTrail.vbo);
        const tArr = tm.toFloat32();
        gl.bufferData(gl.ARRAY_BUFFER, tArr, gl.DYNAMIC_DRAW);
        this.dynTrail.count = tArr.length / 11;
      }

      // 2. Planned Route & Waypoint Beacons (rendered only when user opts into trails/diagnostics)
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
        } else {
          if (this.cameraMode === "chase") {
            this.cameraMode = "orbit";
            if (!awaitingStart && this.state && this.state.latest) {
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
        const awaitingStart = Boolean(this.state && this.state.session_started === false);
        if (awaitingStart) this._preStartUserMoved = true;
        if (this.cameraMode === "chase" && !awaitingStart) {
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
      const awaitingStart = Boolean(this.state && this.state.session_started === false);
      const previewPos = awaitingStart ? this._getActiveStartPreview() : null;
      if (mode === "chase") {
        this._chaseEye = null;
        this._chaseLook = null;
        if (awaitingStart) this._preStartUserMoved = false;
      } else if (mode === "free") {
        if (previewPos) {
          this.freeEye = { x: previewPos.x - 24, y: previewPos.y - 24, z: previewPos.z + 12 };
          this.freeYaw = 0.78;
          this.freePitch = -0.25;
        } else if (!awaitingStart && this.state && this.state.latest) {
          const p = this.state.latest.p_reference;
          const yawR = (this.state.latest.attitude.yaw_deg * Math.PI) / 180;
          this.freeEye = { x: p.x - Math.cos(yawR) * 18, y: p.y - Math.sin(yawR) * 18, z: p.z + 8 };
          this.freeYaw = yawR;
          this.freePitch = -0.22;
        }
      } else if (mode === "inspect") {
        this.dist = 1.8;
        this.pitch = 0.48;
        this.yaw = -0.65;
      } else if (mode === "orbit") {
        if (awaitingStart && !previewPos) {
          this.target = { x: 0, y: 0, z: 12 };
          this.dist = 240.0;
          this.pitch = 0.52;
          this.yaw = -2.2;
          this._preStartUserMoved = false;
        } else if (awaitingStart && previewPos) {
          this.target = { x: previewPos.x, y: previewPos.y, z: Math.max(4.0, previewPos.z * 0.55) };
          this.dist = clamp(36.0 + previewPos.z * 1.45, 42.0, 96.0);
          this.pitch = 0.44;
          this.yaw = -2.15;
          this._preStartUserMoved = false;
        } else {
          this.target = { x: -25, y: -18, z: 12 };
          this.dist = 155.0;
          this.pitch = 0.46;
          this.yaw = -2.35;
        }
      } else if (mode === "top") {
        this.target = previewPos ? { x: previewPos.x, y: previewPos.y, z: 0 } : { x: 0, y: 0, z: 0 };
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
          if (this.camKeys.has("q")) { this.freeEye.z = Math.max(terrainHeight(this.freeEye.x, this.freeEye.y) + 2.0, this.freeEye.z - spd); }
          return {
            eye: { ...this.freeEye },
            look: { x: this.freeEye.x + fx * 20, y: this.freeEye.y + fy * 20, z: this.freeEye.z + fz * 20 },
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

        if (this.cameraMode === "fpv" && previewPos) {
          return {
            eye: { x: previewPos.x + 1.4, y: previewPos.y, z: previewPos.z + 0.35 },
            look: { x: previewPos.x + 45, y: previewPos.y, z: previewPos.z - 2.5 },
            up: { x: 0, y: 0, z: 1 },
          };
        }

        if (this.cameraMode === "inspect" && previewPos) {
          this.target = { ...previewPos };
          const ex = this.target.x + this.dist * Math.cos(this.pitch) * Math.cos(this.yaw);
          const ey = this.target.y + this.dist * Math.cos(this.pitch) * Math.sin(this.yaw);
          const ez = Math.max(terrainHeight(ex, ey) + 2.5, this.target.z + this.dist * Math.sin(this.pitch));
          return { eye: { x: ex, y: ey, z: ez }, look: this.target, up: { x: 0, y: 0, z: 1 } };
        }

        // Smooth panoramic or launch-location framing before flight begins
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
        const ez = Math.max(terrainHeight(ex, ey) + 2.5, this.target.z + this.dist * Math.sin(this.pitch));
        return { eye: { x: ex, y: ey, z: ez }, look: this.target, up: { x: 0, y: 0, z: 1 } };
      }

      const pSmooth = this._smoothRef || (latest && latest.p_reference);
      const attSmooth = this._smoothAtt || (latest && latest.attitude);
      if (this.cameraMode === "inspect" && pSmooth) this.target = { ...pSmooth };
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
          x: p.x + Math.cos(yawR) * 3.0,
          y: p.y + Math.sin(yawR) * 3.0,
          z: p.z - 0.3 - this._chasePitchOffset * 0.6,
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
      if (state === undefined) return;
      const prevStarted = this._lastSessionStarted;
      const nowStarted = state ? state.session_started : undefined;
      this.state = state;
      this._lastSessionStarted = nowStarted;

      if (prevStarted === false && nowStarted === true) {
        this._startPreview = null;
        this._preStartUserMoved = false;
        this._updateStartPinMesh(null);
        this._chaseEye = null;
        this._chaseLook = null;
        this._smoothRef = null;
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
        this._ensureSiteMeshes(state.config.site, state.config.safety);
        this._updateDynamicTrailsAndWaypoints(state);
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
      const proj = mat4Perspective(0.92, aspect, 0.35, 2800.0);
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
      this._drawMesh(this.roadsMesh, ident);
      this._drawMesh(this.cityMesh, ident);
      this._drawMesh(this.cityDetailMesh, ident);
      this._drawMesh(this.treeMesh, ident);
      if (this.buildingsMesh) this._drawMesh(this.buildingsMesh, ident);
      if (this.radarMesh && this._radarPos) {
        const rm = mat4Multiply(
          mat4Translate(this._radarPos.x, this._radarPos.y, this._radarPos.z + 2.8),
          mat4RotateZ(timeSec * 1.4)
        );
        this._drawMesh(this.radarMesh, rm);
      }

      const awaitingStart = Boolean(this.state && this.state.session_started === false);
      const previewPos = awaitingStart ? this._getActiveStartPreview() : null;

      if (awaitingStart && previewPos && this.dynStartPinOpaque && this.dynStartPinOpaque.count > 0) {
        this._drawMesh(this.dynStartPinOpaque, ident);
      }

      // Spin propellers according to live motor RPMs (gentle idle when poised at chosen launch spot)
      const l = this.state && this.state.latest;
      const rpms = awaitingStart
        ? [1600, 1600, 1600, 1600]
        : ((l && l.motor_rpms) || [5200, 5200, 5200, 5200]);
      const spinDirs = [-1, 1, -1, 1];
      for (let i = 0; i < 4; i++) {
        this._propAngles[i] = (this._propAngles[i] + spinDirs[i] * (rpms[i] * 0.0045) * dt * 60) % (Math.PI * 2);
      }

      // Match the 0.22 m physical arm length. Do NOT draw a drone before the user chooses a start location.
      const droneScale = 0.28;
      const showOwnDrone = awaitingStart
        ? (Boolean(previewPos) && this.cameraMode !== "fpv")
        : (Boolean(l) && this.cameraMode !== "fpv");
      const ownPos = awaitingStart
        ? previewPos
        : (this._smoothRef || (l && l.p_reference));
      const ownAtt = awaitingStart
        ? { roll_deg: 0, pitch_deg: 0, yaw_deg: (l && l.attitude ? l.attitude.yaw_deg : 0) }
        : (this._smoothAtt || (l && l.attitude));

      if (showOwnDrone && ownPos && ownAtt) {
        this._drawDroneInstance(ownPos, ownAtt, rpms, droneScale, false, false);
      }

      // 3. Translucent & Overlay Pass (Water, Start Pin Stem, Rotor Blur Discs, Optional Overlays)
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);

      this._drawMesh(this.waterMesh, ident);
      if (awaitingStart && previewPos && this.dynStartPin && this.dynStartPin.count > 0) {
        this._drawMesh(this.dynStartPin, ident);
      }
      if (showOwnDrone && ownPos && ownAtt) {
        this._drawDroneInstance(ownPos, ownAtt, rpms, droneScale, false, true);
      }
      if (this.showDiagnostics) {
        this._drawMesh(this.dynWaypoints, ident);
        this._drawMesh(this.dynTrail, ident);
      }

      if (!awaitingStart && l && this.showGhost && l.e_k > 2.5) {
        const repDraw = this._smoothRep || l.p_reported;
        const attDraw = this._smoothAtt || l.attitude;
        this._drawDroneInstance(repDraw, attDraw, rpms, droneScale, true);
      }

      if (this.geofenceMesh && this.showGeofence) {
        this._drawMesh(this.geofenceMesh, ident);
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
