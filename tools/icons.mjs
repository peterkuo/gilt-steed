// Procedural 24K Fire-Gilt Bronze "Gilt Fox & Steed" (馬上狐) icon generator (180, 192, 512 PNG, zero external deps).
import { deflateSync, crc32 } from 'node:zlib';
import { mkdirSync, writeFileSync } from 'node:fs';

function u32(n) {
  const b = Buffer.alloc(4);
  b.writeUInt32BE(n >>> 0);
  return b;
}

function chunk(type, data) {
  const input = Buffer.concat([Buffer.from(type), data]);
  return Buffer.concat([u32(data.length), input, u32(crc32(input))]);
}

const clamp01 = v => (v < 0 ? 0 : v > 1 ? 1 : v);
const smoothstep = (e0, e1, x) => {
  const t = clamp01((x - e0) / (e1 - e0));
  return t * t * (3 - 2 * t);
};
const mix = (a, b, t) => a + (b - a) * t;

function smin(a, b, k) {
  const h = Math.max(k - Math.abs(a - b), 0) / k;
  return Math.min(a, b) - h * h * k * 0.25;
}

function capDist(px, py, ax, ay, bx, by, ra, rb) {
  const vx = bx - ax, vy = by - ay;
  const wx = px - ax, wy = py - ay;
  const t = clamp01((wx * vx + wy * vy) / (vx * vx + vy * vy || 1e-9));
  const r = ra + (rb - ra) * t;
  return Math.hypot(px - (ax + vx * t), py - (ay + vy * t)) - r;
}

function roundBoxDist(px, py, cx, cy, hx, hy, r) {
  const dx = Math.abs(px - cx) - hx + r;
  const dy = Math.abs(py - cy) - hy + r;
  return Math.hypot(Math.max(dx, 0), Math.max(dy, 0)) + Math.min(Math.max(dx, dy), 0) - r;
}

// 2D Sculptural Relief SDF of Tang Steed + Perched Little Fox + Knurled Stand
function steedFoxSdf(u, v) {
  // Tang Steed facing right (u+: right, v+: down)
  let d = 1e9;
  // Chest, barrel, rounded Tang croup
  d = smin(d, Math.hypot(u - 0.59, v - 0.51) - 0.090, 0.04);
  d = smin(d, capDist(u, v, 0.59, 0.51, 0.36, 0.50, 0.088, 0.094), 0.045);
  d = smin(d, Math.hypot(u - 0.34, v - 0.50) - 0.098, 0.04);

  // Arched horse neck + sculpted head + pricked horse ear
  d = smin(d, capDist(u, v, 0.60, 0.49, 0.68, 0.31, 0.078, 0.050), 0.04);
  d = smin(d, capDist(u, v, 0.56, 0.45, 0.66, 0.28, 0.058, 0.042), 0.035);
  // Horse head & tapered muzzle
  d = smin(d, capDist(u, v, 0.68, 0.28, 0.785, 0.375, 0.044, 0.025), 0.022);
  // Horse pricked ears
  d = smin(d, capDist(u, v, 0.665, 0.26, 0.68, 0.195, 0.017, 0.005), 0.012);
  d = smin(d, capDist(u, v, 0.645, 0.265, 0.65, 0.205, 0.015, 0.005), 0.012);

  // Four distinct legs: 1 spirited raised foreleg + 1 planted foreleg + 2 hind legs
  // Raised foreleg
  const rFore1 = capDist(u, v, 0.62, 0.55, 0.735, 0.615, 0.038, 0.022);
  const rFore2 = capDist(u, v, 0.735, 0.615, 0.695, 0.70, 0.020, 0.019);
  d = smin(d, smin(rFore1, rFore2, 0.012), 0.025);
  // Planted foreleg
  const pFore = capDist(u, v, 0.585, 0.56, 0.595, 0.76, 0.036, 0.021);
  d = smin(d, pFore, 0.022);
  // Hind legs (staggered)
  const hind1 = capDist(u, v, 0.33, 0.55, 0.28, 0.66, 0.044, 0.023);
  const hind1b = capDist(u, v, 0.28, 0.66, 0.295, 0.76, 0.021, 0.021);
  d = smin(d, smin(hind1, hind1b, 0.012), 0.024);
  const hind2 = capDist(u, v, 0.38, 0.56, 0.365, 0.76, 0.036, 0.020);
  d = smin(d, hind2, 0.02);

  // Flowing Tang horse tail
  const hTail1 = capDist(u, v, 0.255, 0.49, 0.19, 0.56, 0.026, 0.028);
  const hTail2 = capDist(u, v, 0.19, 0.56, 0.185, 0.675, 0.028, 0.010);
  d = smin(d, smin(hTail1, hTail2, 0.02), 0.02);

  // Perched Little Fox on the saddle ("馬上狐")!
  // Fox seated body + head + pointed snout + two big triangular fox ears + big fluffy curled tail
  let dFox = capDist(u, v, 0.445, 0.415, 0.49, 0.335, 0.044, 0.038);
  // Fox head & crisp pointed fox snout
  dFox = smin(dFox, Math.hypot(u - 0.50, v - 0.275) - 0.036, 0.018);
  dFox = smin(dFox, capDist(u, v, 0.51, 0.278, 0.568, 0.286, 0.021, 0.007), 0.010);
  // Big pricked triangular fox ears
  dFox = smin(dFox, capDist(u, v, 0.482, 0.252, 0.456, 0.175, 0.019, 0.004), 0.008);
  dFox = smin(dFox, capDist(u, v, 0.508, 0.248, 0.516, 0.172, 0.018, 0.004), 0.008);
  // Large fluffy curled fox tail draped over saddle
  const fTail1 = capDist(u, v, 0.425, 0.42, 0.365, 0.435, 0.018, 0.038);
  const fTail2 = capDist(u, v, 0.365, 0.435, 0.415, 0.475, 0.039, 0.014);
  dFox = smin(dFox, smin(fTail1, fTail2, 0.018), 0.015);

  d = smin(d, dFox, 0.016);

  // Cloud terrace directly under hooves
  const dCloud = roundBoxDist(u, v, 0.48, 0.775, 0.23, 0.022, 0.016);
  d = smin(d, dCloud, 0.014);

  return d;
}

function renderPixel(u, v) {
  // Deep museum charcoal-taupe studio background with warm golden spotlight aura
  const rg = Math.hypot(u - 0.50, (v - 0.48) * 0.96);
  let r = mix(76, 34, clamp01(rg * 1.25));
  let g = mix(70, 31, clamp01(rg * 1.25));
  let b = mix(62, 28, clamp01(rg * 1.25));

  // Desk surface below v = 0.80
  if (v > 0.77) {
    const deskT = smoothstep(0.77, 0.98, v);
    const shadow = smoothstep(0.38, 0.04, Math.hypot((u - 0.49) * 0.9, (v - 0.875) * 3.8));
    r = mix(r, mix(96, 62, deskT) * (1 - 0.52 * shadow), smoothstep(0.77, 0.81, v));
    g = mix(g, mix(89, 57, deskT) * (1 - 0.52 * shadow), smoothstep(0.77, 0.81, v));
    b = mix(b, mix(80, 51, deskT) * (1 - 0.52 * shadow), smoothstep(0.77, 0.81, v));
  }

  // 1. Fixed Lower Dark Walnut Plinth (v = 0.848 .. 0.892)
  const dWalnut = roundBoxDist(u, v, 0.48, 0.868, 0.305, 0.024, 0.010);
  const aWalnut = smoothstep(0.005, -0.002, dWalnut);
  if (aWalnut > 0) {
    const grain = 0.5 + 0.5 * Math.sin(u * 54 + Math.sin(v * 110) * 1.3);
    const bevel = smoothstep(0.862, 0.845, v);
    const wr = mix(54, 88, grain * 0.6) + bevel * 28;
    const wg = mix(34, 56, grain * 0.6) + bevel * 20;
    const wb = mix(22, 36, grain * 0.6) + bevel * 13;
    r = mix(r, wr, aWalnut);
    g = mix(g, wg, aWalnut);
    b = mix(b, wb, aWalnut);
  }

  // 2. Ball-Bearing Seam with Glinting Balls (v = 0.835 .. 0.846)
  const dSeam = roundBoxDist(u, v, 0.48, 0.840, 0.255, 0.007, 0.003);
  const aSeam = smoothstep(0.004, -0.001, dSeam);
  if (aSeam > 0) {
    const ballWave = Math.pow(0.5 + 0.5 * Math.cos((u - 0.48) * 115.0), 4.0);
    r = mix(r, mix(24, 215, ballWave), aSeam);
    g = mix(g, mix(20, 198, ballWave), aSeam);
    b = mix(b, mix(16, 165, ballWave), aSeam);
  }

  // 3. Upper Knurled Gilt Rotating Stand (v = 0.792 .. 0.835)
  const dStand = roundBoxDist(u, v, 0.48, 0.814, 0.282, 0.022, 0.009);
  const aStand = smoothstep(0.005, -0.002, dStand);
  if (aStand > 0) {
    const cylNx = clamp01(((u - 0.48) / 0.282) * 0.5 + 0.5) * 2 - 1;
    const flute = Math.sin((u - 0.48) * 150.0);
    const nx = clamp01((cylNx + flute * 0.28) * 0.5 + 0.5) * 2 - 1;
    const nz = Math.sqrt(Math.max(0.05, 1 - Math.min(0.96, cylNx * cylNx)));
    const light = clamp01(-nx * 0.45 + nz * 0.86);
    const spec = Math.pow(light, 14.0);
    const patina = 0.58 + 0.42 * (0.5 + 0.5 * flute);
    const gr = (mix(105, 244, light) * patina + spec * 95);
    const gg = (mix(68, 188, light) * patina + spec * 86);
    const gb = (mix(22, 74, light) * patina + spec * 62);
    r = mix(r, gr, aStand);
    g = mix(g, gg, aStand);
    b = mix(b, gb, aStand);
  }

  // 4. 24K Fire-Gilt Bronze Sculpture (Tang Steed + Perched Little Fox)
  const d = steedFoxSdf(u, v);
  // Subtle drop shadow behind sculpture
  const dSh = steedFoxSdf(u - 0.014, v - 0.016);
  const aSh = smoothstep(0.032, -0.01, dSh);
  r *= (1 - 0.34 * aSh);
  g *= (1 - 0.34 * aSh);
  b *= (1 - 0.34 * aSh);

  const aSculpt = smoothstep(0.0045, -0.0035, d);
  if (aSculpt > 0) {
    const eps = 0.0035;
    const gx = (steedFoxSdf(u + eps, v) - steedFoxSdf(u - eps, v)) / (2 * eps);
    const gy = (steedFoxSdf(u, v + eps) - steedFoxSdf(u, v - eps)) / (2 * eps);
    // Smooth elliptical dome profile eliminates roof-like medial creases!
    const linDepth = clamp01(-d / 0.068);
    const domeH = Math.sqrt(Math.max(0, 1.0 - (1.0 - linDepth) * (1.0 - linDepth)));
    const slopeScale = Math.sqrt(Math.max(0.04, 1.0 - domeH * domeH)) * 0.88;
    const gLen = Math.hypot(gx, gy) || 1;
    let nx = (gx / gLen) * slopeScale;
    let ny = (gy / gLen) * slopeScale;
    const nz = Math.sqrt(Math.max(0.08, 1.0 - Math.min(0.92, nx * nx + ny * ny)));
    const invL = 1 / Math.hypot(nx, ny, nz);
    nx *= invL; ny *= invL;
    const nzz = nz * invL;
    const depth = domeH;

    // Key studio softbox from top-left + warm rim light from right
    const ndl = Math.max(0, -nx * 0.42 - ny * 0.56 + nzz * 0.71);
    const rim = Math.pow(1.0 - nzz, 2.4) * Math.max(0, nx * 0.6 + 0.4);
    const spec = Math.pow(Math.max(0, -nx * 0.28 - ny * 0.44 + nzz * 0.85), 22.0);
    // Antique bronze patina in inner creases / saddle boundary
    const saddleZone = smoothstep(0.06, 0.01, Math.hypot((u - 0.45) * 0.8, (v - 0.48) * 1.2));
    const brocade = saddleZone * (0.5 + 0.5 * Math.sin(u * 140) * Math.cos(v * 140));
    const patina = mix(0.66, 1.0, smoothstep(0.08, 0.55, depth)) * (1 - 0.22 * brocade);

    // Pale champagne-silver parcel-gilt tip on the curled fox tail
    const foxTailTip = smoothstep(0.045, 0.012, Math.hypot(u - 0.41, v - 0.47));

    let gr = (48 + 196 * ndl + 68 * rim) * patina + spec * 128;
    let gg = (29 + 148 * ndl + 46 * rim) * patina + spec * 116;
    let gb = (10 + 54 * ndl + 16 * rim) * patina + spec * 82;

    if (foxTailTip > 0) {
      gr = mix(gr, gr * 1.05 + 22, foxTailTip * 0.65);
      gg = mix(gg, gg * 1.12 + 28, foxTailTip * 0.65);
      gb = mix(gb, gb * 1.45 + 48, foxTailTip * 0.65);
    }

    r = mix(r, gr, aSculpt);
    g = mix(g, gg, aSculpt);
    b = mix(b, gb, aSculpt);
  }

  return [
    Math.round(clamp01(r / 255) * 255),
    Math.round(clamp01(g / 255) * 255),
    Math.round(clamp01(b / 255) * 255)
  ];
}

mkdirSync('icons', { recursive: true });
for (const n of [180, 192, 512]) {
  const data = Buffer.alloc((n * 3 + 1) * n);
  for (let y = 0; y < n; y++) {
    const rowOff = y * (n * 3 + 1);
    data[rowOff] = 0;
    const v = (y + 0.5) / n;
    for (let x = 0; x < n; x++) {
      const u = (x + 0.5) / n;
      const [r, g, b] = renderPixel(u, v);
      const off = rowOff + 1 + x * 3;
      data[off] = r;
      data[off + 1] = g;
      data[off + 2] = b;
    }
  }
  const png = Buffer.concat([
    Buffer.from('89504e470d0a1a0a', 'hex'),
    chunk('IHDR', Buffer.concat([u32(n), u32(n), Buffer.from([8, 2, 0, 0, 0])])),
    chunk('IDAT', deflateSync(data)),
    chunk('IEND', Buffer.alloc(0))
  ]);
  writeFileSync('icons/app-' + n + '.png', png);
}
