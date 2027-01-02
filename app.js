'use strict';

(() => {
  // ============================================================================
  // PART 1: Pure 3D Sculpture SDF, Surface-Nets + 3-Step Newton Iso-Mesh Baker,
  //         Analytical Lathe Turntable Meshes & Heavy Flywheel Bearing Physics
  // ============================================================================

  const HERO_ANGLE = 32 * (Math.PI / 180); // Classic 3/4 museum viewing angle (~32 deg)

  const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
  const clamp01 = v => (v < 0 ? 0 : v > 1 ? 1 : v);
  const smoothstep = (e0, e1, x) => {
    const t = clamp01((x - e0) / (e1 - e0));
    return t * t * (3 - 2 * t);
  };

  function smin(a, b, k) {
    const h = Math.max(k - Math.abs(a - b), 0) / k;
    return Math.min(a, b) - h * h * k * 0.25;
  }

  function subSdf(d, cut, k) {
    const h = Math.max(k - Math.abs(d + cut), 0) / k;
    return Math.max(d, -cut) + h * h * k * 0.25;
  }

  function sdSphere(px, py, pz, cx, cy, cz, r) {
    const dx = px - cx, dy = py - cy, dz = pz - cz;
    return Math.sqrt(dx * dx + dy * dy + dz * dz) - r;
  }

  function sdTapCap(px, py, pz, ax, ay, az, bx, by, bz, ra, rb) {
    const vx = bx - ax, vy = by - ay, vz = bz - az;
    const wx = px - ax, wy = py - ay, wz = pz - az;
    const len2 = vx * vx + vy * vy + vz * vz || 1e-9;
    let t = (wx * vx + wy * vy + wz * vz) / len2;
    if (t < 0) t = 0;
    else if (t > 1) t = 1;
    const dx = wx - vx * t, dy = wy - vy * t, dz = wz - vz * t;
    return Math.sqrt(dx * dx + dy * dy + dz * dz) - (ra + (rb - ra) * t);
  }

  // Euclidean-accurate IQ ellipsoid (unit gradient magnitude near surface)
  function sdEllipsoid(px, py, pz, cx, cy, cz, rx, ry, rz) {
    const dx = px - cx, dy = py - cy, dz = pz - cz;
    const q0x = dx / rx, q0y = dy / ry, q0z = dz / rz;
    const k0 = Math.sqrt(q0x * q0x + q0y * q0y + q0z * q0z);
    if (k0 < 1e-6) return -Math.min(rx, ry, rz);
    const q1x = dx / (rx * rx), q1y = dy / (ry * ry), q1z = dz / (rz * rz);
    const k1 = Math.sqrt(q1x * q1x + q1y * q1y + q1z * q1z);
    return k0 * (k0 - 1.0) / Math.max(1e-6, k1);
  }

  // Flat-bottomed flared hoof frustum along an axis A -> B
  function sdHoof(px, py, pz, ax, ay, az, bx, by, bz, ra, rb) {
    const vx = bx - ax, vy = by - ay, vz = bz - az;
    const len = Math.sqrt(vx * vx + vy * vy + vz * vz) || 1e-6;
    const ux = vx / len, uy = vy / len, uz = vz / len;
    const wx = px - ax, wy = py - ay, wz = pz - az;
    const h = wx * ux + wy * uy + wz * uz;
    const rx = wx - ux * h, ry = wy - uy * h, rz = wz - uz * h;
    const rad = Math.sqrt(rx * rx + ry * ry + rz * rz);
    const t = clamp01(h / len);
    const targetR = ra + (rb - ra) * t;
    const dSide = rad - targetR;
    const dCap = Math.max(-h, h - len);
    const outSide = Math.max(dSide, 0);
    const outCap = Math.max(dCap, 0);
    return Math.sqrt(outSide * outSide + outCap * outCap) + Math.min(Math.max(dSide, dCap), 0) - 0.005;
  }

  // Precomputed rotation constants for Contrapposto:
  // Horse head subtly turns -8.5 deg toward -Z; Perched Little Fox turns +24 deg toward +Z
  const H_YAW = -8.5 * (Math.PI / 180);
  const HC = Math.cos(H_YAW), HS = Math.sin(H_YAW);

  const F_YAW = 24.0 * (Math.PI / 180);
  const FC = Math.cos(F_YAW), FS = Math.sin(F_YAW);

  // Sculpted triangular ear blade in a local ear frame (origin at ear base, +ey along ear axis)
  function sdTriEar(lx, ly, lz, height, baseW, baseT, tipR) {
    const t = clamp01(ly / height);
    const w = baseW * (1.0 - 0.82 * t) + tipR;
    const th = baseT * (1.0 - 0.72 * t) + tipR * 0.85;
    const bendX = -0.010 * Math.sin(t * Math.PI);
    const dx = (lx - bendX) / th;
    const dz = lz / w;
    const dy = (ly - clamp(ly, 0, height)) / tipR;
    const rCross = Math.sqrt(dx * dx + dz * dz);
    const scale = Math.min(w, th);
    const rOut = Math.max(rCross - 1.0, 0);
    let d = (Math.sqrt(rOut * rOut + dy * dy) + Math.min(rCross - 1.0, 0)) * scale;
    if (t > 0.10 && t < 0.84) {
      const hW = w * 0.56;
      const hT = th * 0.75;
      const cdx = (lx - bendX - th * 0.55) / hT;
      const cdz = lz / hW;
      const cdy = (ly - height * 0.45) / (height * 0.34);
      const dConcha = (Math.sqrt(cdx * cdx + cdz * cdz + cdy * cdy) - 1.0) * Math.min(hW, hT);
      d = subSdf(d, dConcha, 0.007);
    }
    return d;
  }

  // Master Analytical SDF of Tang Dynasty Steed + Brocade Saddle + Perched Little Fox + Cloud Terrace
  function evalSculptureSdf(x, y, z) {
    let d = 1e9;

    // ------------------------------------------------------------------------
    // 1. Auspicious Cloud Bronze Terrace (y = -0.185 .. -0.055)
    // ------------------------------------------------------------------------
    if (y < 0.08 && Math.abs(x) < 0.82 && Math.abs(z) < 0.48) {
      const qx = x + 0.01;
      const qxS = qx / 0.70, qzS = z / 0.365;
      const rOval = Math.sqrt(qxS * qxS + qzS * qzS);
      const dSide = (rOval - 1.0) * 0.46;
      const dVert = Math.abs(y - (-0.120)) - 0.064;
      const oS = Math.max(dSide, 0), oV = Math.max(dVert, 0);
      const dSlab = Math.sqrt(oS * oS + oV * oV) + Math.min(Math.max(dSide, dVert), 0) - 0.022;
      d = dSlab;

      // 8 sculpted auspicious cloud volutes + subtle carved top cloud relief on terrace deck
      if (dSlab < 0.14) {
        const az = Math.atan2(qzS, qxS);
        const cloudWave = 0.018 * Math.cos(az * 8.0) + 0.008 * Math.sin(az * 16.0);
        const rD = (rOval - 0.96) * 0.44, yD = y - (-0.105);
        const dRim = Math.sqrt(rD * rD + yD * yD) - (0.036 + cloudWave);
        d = smin(d, dRim, 0.024);
      }
    }

    // ------------------------------------------------------------------------
    // 2. Tang Steed Torso (Broad Pectorals, Ribcage, Slim Waist, Rounded Croup)
    // ------------------------------------------------------------------------
    if (x > -0.72 && x < 0.66 && y > 0.42 && y < 1.06 && Math.abs(z) < 0.34) {
      // Fore-chest & ribcage barrel
      let dBody = sdTapCap(x, y, z, 0.40, 0.735, 0.0, 0.14, 0.725, 0.0, 0.194, 0.204);
      dBody = smin(dBody, sdTapCap(x, y, z, 0.14, 0.725, 0.0, -0.17, 0.738, 0.0, 0.204, 0.192), 0.05);
      // Belly fullness
      dBody = smin(dBody, sdEllipsoid(x, y, z, 0.03, 0.685, 0.0, 0.27, 0.185, 0.174), 0.05);
      // Pair of muscular cleft pectorals (front chest)
      const azAbs = Math.abs(z);
      dBody = smin(dBody, sdEllipsoid(x, y, azAbs, 0.455, 0.675, 0.076, 0.112, 0.122, 0.084), 0.048);
      // Pair of muscular shoulder blades (withers/scapula)
      dBody = smin(dBody, sdEllipsoid(x, y, azAbs, 0.34, 0.81, 0.088, 0.135, 0.135, 0.078), 0.055);
      // Rounded Tang Croup & Left/Right Gluteal Haunches
      dBody = smin(dBody, sdTapCap(x, y, z, -0.17, 0.738, 0.0, -0.39, 0.785, 0.0, 0.192, 0.210), 0.055);
      dBody = smin(dBody, sdEllipsoid(x, y, azAbs, -0.435, 0.778, 0.084, 0.178, 0.184, 0.130), 0.058);
      d = smin(d, dBody, 0.03);
    }

    // ------------------------------------------------------------------------
    // 3. Proud Arched Tang Neck, Sculpted Head, Pricked Ears & Parted Mane
    // ------------------------------------------------------------------------
    if (x > 0.12 && x < 0.96 && y > 0.56 && y < 1.50 && Math.abs(z + 0.03) < 0.28) {
      // Laterally sculpted arched neck rising from chest/withers to poll (subtle -Z turn)
      const zScale = 1.24;
      let dNeck = sdTapCap(x, y, z * zScale, 0.38, 0.75, -0.005, 0.50, 0.98, -0.024, 0.156, 0.118);
      dNeck = smin(dNeck, sdTapCap(x, y, z * zScale, 0.50, 0.98, -0.024, 0.575, 1.175, -0.044, 0.118, 0.088), 0.045);
      // Proud convex muscular Tang neck crest
      let dCrest = sdTapCap(x, y, z * 1.38, 0.29, 0.88, -0.004, 0.435, 1.10, -0.022, 0.126, 0.104);
      dCrest = smin(dCrest, sdTapCap(x, y, z * 1.38, 0.435, 1.10, -0.022, 0.555, 1.255, -0.044, 0.104, 0.076), 0.045);
      dNeck = smin(dNeck, dCrest, 0.045);

      // Clean throatlatch undercut beneath jaw so head separates crisply from neck
      const dThroatCut = sdSphere(x, y, z, 0.648, 1.045, -0.048, 0.050);
      dNeck = subSdf(dNeck, dThroatCut, 0.036);

      // Sculpted parted Tang mane ridge & 5 graceful locks on +Z side of neck
      const dManeRidge = sdTapCap(x, y, z, 0.27, 0.95, -0.006, 0.55, 1.29, -0.042, 0.034, 0.026);
      dNeck = smin(dNeck, dManeRidge, 0.018);
      if (y > 0.88 && y < 1.28 && x > 0.26 && x < 0.58 && z > -0.04 && z < 0.15) {
        for (let m = 0; m < 5; m++) {
          const mt = m / 4;
          const mx0 = 0.30 + mt * 0.22;
          const my0 = 0.97 + mt * 0.27;
          const mz0 = -0.008 - mt * 0.030;
          const dLock = sdTapCap(
            x, y, z,
            mx0, my0, mz0 + 0.025,
            mx0 + 0.025, my0 - 0.115, mz0 + 0.095 - mt * 0.018,
            0.020, 0.009
          );
          dNeck = smin(dNeck, dLock, 0.010);
        }
      }

      // Horse Head in local rotated frame centered at Poll (0.595, 1.232, -0.044)
      const dxH = x - 0.595, dyH = y - 1.232, dzH = z - (-0.044);
      const hx = dxH * HC + dzH * HS;
      const hy = dyH;
      const hz = -dxH * HS + dzH * HC;
      const hzAbs = Math.abs(hz);

      // Cranium & flat equine cheek jowls
      let dHead = sdSphere(hx, hy, hz, 0.022, 0.006, 0.0, 0.073);
      dHead = smin(dHead, sdEllipsoid(hx, hy, hzAbs, 0.044, -0.066, 0.036, 0.072, 0.072, 0.041), 0.026);
      // Straight tapered nasal bridge to refined muzzle
      dHead = smin(dHead, sdTapCap(hx, hy, hz, 0.042, 0.008, 0.0, 0.238, -0.210, 0.0, 0.060, 0.040), 0.028);
      // Lower jaw & chin
      dHead = smin(dHead, sdTapCap(hx, hy, hz, 0.052, -0.086, 0.0, 0.212, -0.240, 0.0, 0.048, 0.032), 0.024);
      // Flared nostrils + indented nostril cavities + parted lip groove
      dHead = smin(dHead, sdSphere(hx, hy, hzAbs, 0.242, -0.194, 0.027, 0.021), 0.012);
      dHead = subSdf(dHead, sdSphere(hx, hy, hzAbs, 0.257, -0.196, 0.030, 0.011), 0.005);
      dHead = subSdf(dHead, sdTapCap(hx, hy, hz, 0.195, -0.228, -0.032, 0.238, -0.240, 0.032, 0.007, 0.007), 0.005);
      // Brow ridge & protruding horse eyeballs
      dHead = smin(dHead, sdSphere(hx, hy, hzAbs, 0.085, -0.020, 0.052, 0.025), 0.012);
      dHead = Math.min(dHead, sdSphere(hx, hy, hzAbs, 0.092, -0.026, 0.059, 0.0185));
      // Forelock tuft between ears
      dHead = smin(dHead, sdTapCap(hx, hy, hz, 0.005, 0.068, 0.0, 0.068, 0.018, 0.0, 0.022, 0.011), 0.012);

      // Pair of alert pricked Tang horse ears
      if (hy > 0.02) {
        const ex = hx - (-0.008);
        const ey = hy - 0.046;
        const ez = hzAbs - 0.044;
        // Tilt ear slightly forward (+10 deg) and outward (+14 deg)
        const earY = ey * 0.96 + ex * 0.16 + ez * 0.22;
        const earX = ex * 0.98 - ey * 0.16;
        const earZ = ez * 0.97 - ey * 0.22;
        const dEar = sdTriEar(earX, earY, earZ, 0.146, 0.027, 0.018, 0.0095);
        dHead = smin(dHead, dEar, 0.012);
      }

      d = smin(d, smin(dNeck, dHead, 0.028), 0.042);
    }

    // ------------------------------------------------------------------------
    // 4. Four Articulated Horse Legs (1 Spirited Raised Foreleg + 3 Planted)
    // ------------------------------------------------------------------------
    if (y < 0.78) {
      // Front legs bounding check
      if (x > 0.20) {
        // (a) Front-Right Leg (+Z = +0.148): Spiritedly Raised Tang Parade Pose!
        if (z > -0.02) {
          let dFR = sdTapCap(x, y, z, 0.42, 0.66, 0.128, 0.395, 0.515, 0.146, 0.090, 0.062);
          dFR = smin(dFR, sdTapCap(x, y, z, 0.395, 0.515, 0.146, 0.635, 0.405, 0.152, 0.058, 0.040), 0.018);
          dFR = smin(dFR, sdSphere(x, y, z, 0.642, 0.405, 0.152, 0.043), 0.012); // Carpus knee
          dFR = smin(dFR, sdTapCap(x, y, z, 0.635, 0.405, 0.152, 0.550, 0.215, 0.150, 0.034, 0.032), 0.014);
          dFR = smin(dFR, sdSphere(x, y, z, 0.548, 0.212, 0.150, 0.038), 0.010); // Fetlock ankle
          dFR = smin(dFR, sdTapCap(x, y, z, 0.548, 0.212, 0.150, 0.505, 0.155, 0.148, 0.030, 0.034), 0.010);
          const dHoofFR = sdHoof(x, y, z, 0.508, 0.160, 0.148, 0.468, 0.105, 0.146, 0.036, 0.049);
          dFR = smin(dFR, dHoofFR, 0.008);
          d = smin(d, dFR, 0.038);
        }
        // (b) Front-Left Leg (-Z = -0.148): Solid Planted Pillar Foreleg
        if (z < 0.02) {
          let dFL = sdTapCap(x, y, z, 0.41, 0.66, -0.128, 0.380, 0.505, -0.146, 0.090, 0.062);
          dFL = smin(dFL, sdTapCap(x, y, z, 0.380, 0.505, -0.146, 0.390, 0.300, -0.148, 0.058, 0.040), 0.018);
          dFL = smin(dFL, sdSphere(x, y, z, 0.394, 0.300, -0.148, 0.043), 0.012);
          dFL = smin(dFL, sdTapCap(x, y, z, 0.390, 0.300, -0.148, 0.390, 0.072, -0.148, 0.034, 0.032), 0.014);
          dFL = smin(dFL, sdSphere(x, y, z, 0.390, 0.070, -0.148, 0.039), 0.010);
          dFL = smin(dFL, sdTapCap(x, y, z, 0.390, 0.070, -0.148, 0.412, -0.005, -0.148, 0.031, 0.035), 0.010);
          const dHoofFL = sdHoof(x, y, z, 0.412, -0.002, -0.148, 0.426, -0.062, -0.148, 0.037, 0.051);
          dFL = smin(dFL, dHoofFL, 0.008);
          d = smin(d, dFL, 0.038);
        }
      }

      // Hind legs & sweeping horse tail bounding check
      if (x < -0.18) {
        // (c) Hind-Right Leg (+Z = +0.148): Extended Back Stride with Crisp Pointed Hock
        if (z > -0.02 && x > -0.68) {
          let dHR = sdTapCap(x, y, z, -0.42, 0.66, 0.132, -0.555, 0.315, 0.150, 0.104, 0.043);
          dHR = smin(dHR, sdSphere(x, y, z, -0.582, 0.330, 0.150, 0.029), 0.016); // Pointed hock heel
          dHR = smin(dHR, sdTapCap(x, y, z, -0.555, 0.315, 0.150, -0.525, 0.072, 0.148, 0.035, 0.032), 0.014);
          dHR = smin(dHR, sdSphere(x, y, z, -0.525, 0.070, 0.148, 0.038), 0.010);
          dHR = smin(dHR, sdTapCap(x, y, z, -0.525, 0.070, 0.148, -0.505, -0.005, 0.148, 0.031, 0.035), 0.010);
          const dHoofHR = sdHoof(x, y, z, -0.505, -0.002, 0.148, -0.492, -0.062, 0.148, 0.037, 0.051);
          dHR = smin(dHR, dHoofHR, 0.008);
          d = smin(d, dHR, 0.038);
        }
        // (d) Hind-Left Leg (-Z = -0.148): Forward-Stepped Supporting Stride
        if (z < 0.02 && x > -0.56) {
          let dHL = sdTapCap(x, y, z, -0.36, 0.66, -0.132, -0.420, 0.315, -0.150, 0.102, 0.043);
          dHL = smin(dHL, sdSphere(x, y, z, -0.446, 0.330, -0.150, 0.029), 0.016);
          dHL = smin(dHL, sdTapCap(x, y, z, -0.420, 0.315, -0.150, -0.390, 0.072, -0.148, 0.035, 0.032), 0.014);
          dHL = smin(dHL, sdSphere(x, y, z, -0.390, 0.070, -0.148, 0.038), 0.010);
          dHL = smin(dHL, sdTapCap(x, y, z, -0.390, 0.070, -0.148, -0.368, -0.005, -0.148, 0.031, 0.035), 0.010);
          const dHoofHL = sdHoof(x, y, z, -0.368, -0.002, -0.148, -0.354, -0.062, -0.148, 0.037, 0.051);
          dHL = smin(dHL, dHoofHL, 0.008);
          d = smin(d, dHL, 0.038);
        }
      }
    }

    // Flowing Sculpted 5-Segment Tang S-Curve Horse Tail (silky smooth plume, tucked cleanly above chest line in 90-deg front view)
    if (x < -0.50 && y > 0.22 && y < 0.92 && Math.abs(z) < 0.16) {
      let dHTail = sdTapCap(x, y, z, -0.575, 0.815, 0.0, -0.685, 0.784, -0.008, 0.046, 0.058);
      dHTail = smin(dHTail, sdTapCap(x, y, z, -0.685, 0.784, -0.008, -0.760, 0.680, -0.016, 0.058, 0.063), 0.032);
      dHTail = smin(dHTail, sdTapCap(x, y, z, -0.760, 0.680, -0.016, -0.784, 0.525, -0.020, 0.063, 0.051), 0.032);
      dHTail = smin(dHTail, sdTapCap(x, y, z, -0.784, 0.525, -0.020, -0.764, 0.385, -0.004, 0.051, 0.032), 0.030);
      dHTail = smin(dHTail, sdTapCap(x, y, z, -0.764, 0.385, -0.004, -0.728, 0.285, 0.018, 0.032, 0.015), 0.024);
      d = smin(d, dHTail, 0.028);
    }

    // ------------------------------------------------------------------------
    // 5. Ornate Brocade Saddle Blanket & Pommel/Cantle Throne Cushion
    // ------------------------------------------------------------------------
    if (x > -0.26 && x < 0.30 && y > 0.54 && y < 1.02 && Math.abs(z) < 0.30) {
      const sy = y - 0.695, sz = z * 0.96;
      const rCyl = Math.sqrt(sy * sy + sz * sz);
      const dShell = Math.abs(rCyl - 0.214) - 0.018;
      const skirtHalfX = 0.205 - 0.025 * clamp01((0.76 - y) * 3.0);
      const dBoxX = Math.abs(x - 0.018) - skirtHalfX;
      const qsx = (x - 0.018) / 0.21;
      const dMinY = 0.595 + 0.04 * qsx * qsx - y;
      const dCloth = Math.max(dShell, dBoxX, dMinY);
      const dPad = sdEllipsoid(x, y, z, 0.018, 0.905, 0.01, 0.175, 0.038, 0.145);
      const dPommel = sdTapCap(x, y, z, 0.185, 0.935, -0.085, 0.185, 0.935, 0.095, 0.024, 0.024);
      const dCantle = sdTapCap(x, y, z, -0.150, 0.938, -0.090, -0.150, 0.938, 0.100, 0.025, 0.025);
      let dSaddle = smin(dCloth, dPad, 0.018);
      dSaddle = smin(dSaddle, Math.min(dPommel, dCantle), 0.016);
      d = smin(d, dSaddle, 0.009);
    }

    // ------------------------------------------------------------------------
    // 6. Perched Little Fox ("馬上狐 ＝ 馬上福")
    // ------------------------------------------------------------------------
    if (x > -0.38 && x < 0.32 && y > 0.66 && y < 1.52 && z > -0.18 && z < 0.40) {
      let dFox = 1e9;

      // Seated rump & tucked hind thighs/paws on saddle cushion
      dFox = sdSphere(x, y, z, -0.068, 0.985, 0.016, 0.086);
      dFox = smin(dFox, sdEllipsoid(x, y, z, -0.038, 0.955, 0.016 + 0.072, 0.064, 0.048, 0.044), 0.024);
      dFox = smin(dFox, sdEllipsoid(x, y, z, -0.038, 0.955, 0.016 - 0.070, 0.064, 0.048, 0.044), 0.024);
      dFox = smin(dFox, sdSphere(x, y, z, 0.032, 0.930, 0.080, 0.024), 0.014);
      dFox = smin(dFox, sdSphere(x, y, z, 0.036, 0.930, -0.048, 0.024), 0.014);

      // Arched slender fox torso rising forward-up + plush diamond chest bib
      dFox = smin(dFox, sdTapCap(x, y, z, -0.056, 0.995, 0.018, 0.056, 1.128, 0.046, 0.080, 0.072), 0.032);
      // Plush sculpted chest ruff plume
      dFox = smin(dFox, sdTapCap(x, y, z, 0.104, 1.110, 0.062, 0.100, 1.012, 0.056, 0.050, 0.022), 0.022);

      // Two distinct dainty front legs & little paws planted on front of saddle
      const dFoxLegL = smin(
        sdTapCap(x, y, z, 0.074, 1.072, 0.010, 0.126, 0.934, 0.012, 0.027, 0.021),
        sdSphere(x, y, z, 0.132, 0.930, 0.012, 0.024),
        0.010
      );
      const dFoxLegR = smin(
        sdTapCap(x, y, z, 0.066, 1.072, 0.082, 0.114, 0.934, 0.086, 0.027, 0.021),
        sdSphere(x, y, z, 0.120, 0.930, 0.086, 0.024),
        0.010
      );
      dFox = smin(dFox, Math.min(dFoxLegL, dFoxLegR), 0.018);

      // Expressive Fox Head rotated +24 deg toward +Z (centered at 0.082, 1.246, 0.064)
      const dxF = x - 0.082, dyF = y - 1.246, dzF = z - 0.064;
      const fx = dxF * FC + dzF * FS;
      const fy = dyF;
      const fz = -dxF * FS + dzF * FC;
      const fzAbs = Math.abs(fz);

      // Fox neck connector
      dFox = smin(dFox, sdTapCap(x, y, z, 0.056, 1.135, 0.046, 0.080, 1.225, 0.062, 0.062, 0.054), 0.024);

      // Rounded fox cranium + wide diamond cheek ruffs (heart-shaped fox face!)
      let dFHead = sdSphere(fx, fy, fz, 0.0, 0.0, 0.0, 0.071);
      dFHead = smin(dFHead, sdTapCap(fx, fy, fzAbs, 0.012, -0.018, 0.036, -0.006, -0.028, 0.090, 0.044, 0.012), 0.020);

      // Signature Crisp Pointed Fox Snout + Tiny Button Nose Bead
      dFHead = smin(dFHead, sdTapCap(fx, fy, fz, 0.036, -0.010, 0.0, 0.146, -0.026, 0.0, 0.041, 0.0135), 0.018);
      dFHead = Math.min(dFHead, sdSphere(fx, fy, fz, 0.153, -0.022, 0.0, 0.0135)); // Nose bead

      // Two gleaming obsidian-gold fox eye beads
      dFHead = Math.min(dFHead, sdSphere(fx, fy, fzAbs, 0.055, 0.008, 0.036, 0.0165));

      // Pair of LARGE, Pricked V-Splayed Triangular Fox Ears (reaching y ~ 1.45!)
      if (fy > 0.01) {
        const efx = fx - (-0.006);
        const efy = fy - 0.045;
        const efz = fzAbs - 0.034;
        // Splay outward 23 deg and slightly forward 7 deg
        const earFY = efy * 0.914 + efz * 0.390 + efx * 0.110;
        const earFX = efx * 0.994 - efy * 0.110;
        const earFZ = efz * 0.921 - efy * 0.390;
        const dFoxEar = sdTriEar(earFX, earFY, earFZ, 0.168, 0.045, 0.022, 0.0095);
        dFHead = smin(dFHead, dFoxEar, 0.012);
      }
      dFox = smin(dFox, dFHead, 0.020);

      // Signature Large Fluffy Curled Fox Tail (sleek tear-drop luxury brush draped smoothly over +Z flank!)
      let dFTail = sdTapCap(x, y, z, -0.105, 0.968, 0.014, -0.215, 0.942, 0.118, 0.034, 0.064);
      dFTail = smin(dFTail, sdTapCap(x, y, z, -0.215, 0.942, 0.118, -0.245, 0.858, 0.222, 0.064, 0.084), 0.034);
      dFTail = smin(dFTail, sdTapCap(x, y, z, -0.245, 0.858, 0.222, -0.168, 0.772, 0.266, 0.084, 0.076), 0.034);
      dFTail = smin(dFTail, sdTapCap(x, y, z, -0.168, 0.772, 0.266, -0.052, 0.742, 0.262, 0.076, 0.046), 0.030);
      dFTail = smin(dFTail, sdTapCap(x, y, z, -0.052, 0.742, 0.262, 0.046, 0.760, 0.232, 0.046, 0.016), 0.022);

      dFox = smin(dFox, dFTail, 0.016);

      // Crisp contact join between Fox and Saddle (k = 0.012 keeps crisp dark crease under paws & rump!)
      d = smin(d, dFox, 0.012);
    }

    return d;
  }

  // Material Zone Classifier for Sculpture Vertices:
  // 0.0 = 24K Fire-Gilt Bronze (horse, fox, cloud terrace)
  // 1.0 = Chased Brocade Saddle Blanket (copper-gold relief damask)
  // 2.0 = Pale Champagne-Silver Parcel-Gilt Accent (fox fluffy tail tip & chest ruff)
  // 3.0 = Mirror Obsidian-Bronze (fox eyes, fox nose bead, horse eyes)
  function evalSculptureMat(x, y, z) {
    // Check fox eyes & fox nose bead
    const dxF = x - 0.082, dyF = y - 1.246, dzF = z - 0.064;
    const fx = dxF * FC + dzF * FS;
    const fy = dyF;
    const fz = Math.abs(-dxF * FS + dzF * FC);
    const feX = fx - 0.055, feY = fy - 0.008, feZ = fz - 0.036;
    if (feX * feX + feY * feY + feZ * feZ < 0.021 * 0.021) return 3.0;
    const fnX = fx - 0.153, fnY = fy + 0.022;
    if (fnX * fnX + fnY * fnY + fz * fz < 0.018 * 0.018) return 3.0;

    // Check horse eyes
    const dxH = x - 0.595, dyH = y - 1.232, dzH = z + 0.044;
    const hx = dxH * HC + dzH * HS;
    const hy = dyH;
    const hz = Math.abs(-dxH * HS + dzH * HC);
    const heX = hx - 0.092, heY = hy + 0.026, heZ = hz - 0.059;
    if (heX * heX + heY * heY + heZ * heZ < 0.023 * 0.023) return 3.0;

    // Check fox fluffy tail tip & chest ruff (strictly on fox brush tip/chest, never bleeding onto saddle!)
    if (z > 0.215 && x > -0.09 && x < 0.075 && y > 0.71 && y < 0.81) {
      const dTipSeg = sdTapCap(x, y, z, -0.052, 0.742, 0.262, 0.046, 0.760, 0.232, 0.046, 0.016);
      if (dTipSeg < 0.008) return 2.0;
    }
    if (x > 0.06 && x < 0.16 && y > 0.99 && y < 1.16 && z > 0.01 && z < 0.12) {
      if (sdTapCap(x, y, z, 0.108, 1.110, 0.064, 0.102, 1.012, 0.058, 0.040, 0.018) < 0.008) return 2.0;
    }

    // Check brocade saddle blanket (exclude fox paws/body/tail overlapping it)
    if (x > -0.225 && x < 0.245 && y > 0.58 && y < 0.968 && Math.abs(z) < 0.255) {
      const dFTail = Math.min(
        sdTapCap(x, y, z, -0.215, 0.942, 0.118, -0.245, 0.858, 0.222, 0.070, 0.090),
        sdTapCap(x, y, z, -0.245, 0.858, 0.222, -0.168, 0.772, 0.266, 0.090, 0.082),
        sdTapCap(x, y, z, -0.168, 0.772, 0.266, -0.052, 0.742, 0.262, 0.082, 0.052),
        sdTapCap(x, y, z, -0.052, 0.742, 0.262, 0.046, 0.760, 0.232, 0.052, 0.022)
      );
      const dFoxSeat = Math.min(
        sdSphere(x, y, z, -0.068, 0.985, 0.016, 0.092),
        sdSphere(x, y, z, 0.132, 0.930, 0.012, 0.028),
        sdSphere(x, y, z, 0.120, 0.930, 0.086, 0.028)
      );
      if (dFTail > 0.008 && dFoxSeat > 0.006 && y < 0.945) {
        const sy = y - 0.695, sz = z * 0.96;
        if (sy * sy + sz * sz > 0.205 * 0.205 || y > 0.895) return 1.0;
      }
    }

    return 0.0;
  }

  function evalSdfGradFast(x, y, z, f0, out) {
    const e = 0.0020;
    out[0] = (evalSculptureSdf(x + e, y, z) - f0) / e;
    out[1] = (evalSculptureSdf(x, y + e, z) - f0) / e;
    out[2] = (evalSculptureSdf(x, y, z + e) - f0) / e;
    return out;
  }

  function evalSdfGrad(x, y, z, out) {
    const e = 0.0022;
    const gx = (evalSculptureSdf(x + e, y, z) - evalSculptureSdf(x - e, y, z)) / (2 * e);
    const gy = (evalSculptureSdf(x, y + e, z) - evalSculptureSdf(x, y - e, z)) / (2 * e);
    const gz = (evalSculptureSdf(x, y, z + e) - evalSculptureSdf(x, y, z - e)) / (2 * e);
    out[0] = gx;
    out[1] = gy;
    out[2] = gz;
    return out;
  }

  // Fast Watertight Surface-Nets + Tangential Relaxation + 3-Step Newton Projection Baker
  // Vertex stride: 8 floats [px, py, pz, nx, ny, nz, cavityAO, matId]
  function bakeSculptureMesh(voxelStep = 0.0155) {
    const X0 = -0.90, X1 = 0.96;
    const Y0 = -0.22, Y1 = 1.54;
    const Z0 = -0.45, Z1 = 0.45;
    const h = voxelStep;

    const NX = Math.ceil((X1 - X0) / h) + 1;
    const NY = Math.ceil((Y1 - Y0) / h) + 1;
    const NZ = Math.ceil((Z1 - Z0) / h) + 1;
    const strideY = NZ;
    const strideX = NY * NZ;
    const totalGrid = NX * NY * NZ;

    const field = new Float32Array(totalGrid);

    // 4x4x4 Coarse-block culling (skips ~88% empty space safely; max offset from center is 1.5*sqrt(3)*h = 2.60*h)
    const BX = Math.ceil(NX / 4);
    const BY = Math.ceil(NY / 4);
    const BZ = Math.ceil(NZ / 4);
    const safeRadius = h * 3.35;

    for (let bx = 0; bx < BX; bx++) {
      const ix0 = bx * 4;
      const ix1 = Math.min(NX, ix0 + 4);
      const cx = X0 + (ix0 + 1.5) * h;
      for (let by = 0; by < BY; by++) {
        const iy0 = by * 4;
        const iy1 = Math.min(NY, iy0 + 4);
        const cy = Y0 + (iy0 + 1.5) * h;
        for (let bz = 0; bz < BZ; bz++) {
          const iz0 = bz * 4;
          const iz1 = Math.min(NZ, iz0 + 4);
          const cz = Z0 + (iz0 + 1.5) * h;
          const dc = evalSculptureSdf(cx, cy, cz);
          if (Math.abs(dc) > safeRadius) {
            for (let ix = ix0; ix < ix1; ix++) {
              const baseX = ix * strideX;
              for (let iy = iy0; iy < iy1; iy++) {
                const baseXY = baseX + iy * strideY;
                for (let iz = iz0; iz < iz1; iz++) {
                  field[baseXY + iz] = dc;
                }
              }
            }
          } else {
            for (let ix = ix0; ix < ix1; ix++) {
              const px = X0 + ix * h;
              const baseX = ix * strideX;
              for (let iy = iy0; iy < iy1; iy++) {
                const py = Y0 + iy * h;
                const baseXY = baseX + iy * strideY;
                for (let iz = iz0; iz < iz1; iz++) {
                  field[baseXY + iz] = evalSculptureSdf(px, py, Z0 + iz * h);
                }
              }
            }
          }
        }
      }
    }

    // 12 edges of a unit cell: pairs of corner offsets (dx, dy, dz)
    const CX = [0, 1, 0, 1, 0, 1, 0, 1];
    const CY = [0, 0, 1, 1, 0, 0, 1, 1];
    const CZ = [0, 0, 0, 0, 1, 1, 1, 1];
    const EDGES = [
      0, 1, 2, 3, 4, 5, 6, 7, // X edges
      0, 2, 1, 3, 4, 6, 5, 7, // Y edges
      0, 4, 1, 5, 2, 6, 3, 7  // Z edges
    ];

    const cellStrideY = NZ - 1;
    const cellStrideX = (NY - 1) * (NZ - 1);
    const cellToVert = new Int32Array((NX - 1) * (NY - 1) * (NZ - 1)).fill(-1);

    let maxEstVerts = 65536;
    let pos = new Float32Array(maxEstVerts * 3);
    let origPos = new Float32Array(maxEstVerts * 3);
    let vertCount = 0;

    const cVal = new Float32Array(8);
    for (let ix = 0; ix < NX - 1; ix++) {
      const gX = ix * strideX;
      const cX = ix * cellStrideX;
      for (let iy = 0; iy < NY - 1; iy++) {
        const gXY = gX + iy * strideY;
        const cXY = cX + iy * cellStrideY;
        for (let iz = 0; iz < NZ - 1; iz++) {
          const g0 = gXY + iz;
          const v0 = field[g0];
          const v1 = field[g0 + strideX];
          const v2 = field[g0 + strideY];
          const v3 = field[g0 + strideX + strideY];
          const v4 = field[g0 + 1];
          const v5 = field[g0 + strideX + 1];
          const v6 = field[g0 + strideY + 1];
          const v7 = field[g0 + strideX + strideY + 1];

          const mask = (v0 < 0 ? 1 : 0) | (v1 < 0 ? 2 : 0) | (v2 < 0 ? 4 : 0) | (v3 < 0 ? 8 : 0) |
            (v4 < 0 ? 16 : 0) | (v5 < 0 ? 32 : 0) | (v6 < 0 ? 64 : 0) | (v7 < 0 ? 128 : 0);
          if (mask === 0 || mask === 255) continue;

          cVal[0] = v0; cVal[1] = v1; cVal[2] = v2; cVal[3] = v3;
          cVal[4] = v4; cVal[5] = v5; cVal[6] = v6; cVal[7] = v7;

          let sx = 0, sy = 0, sz = 0, crossings = 0;
          for (let e = 0; e < 24; e += 2) {
            const a = EDGES[e], b = EDGES[e + 1];
            const da = cVal[a], db = cVal[b];
            if ((da < 0) !== (db < 0)) {
              const t = da / (da - db);
              sx += CX[a] + (CX[b] - CX[a]) * t;
              sy += CY[a] + (CY[b] - CY[a]) * t;
              sz += CZ[a] + (CZ[b] - CZ[a]) * t;
              crossings++;
            }
          }

          if (vertCount >= maxEstVerts) {
            maxEstVerts *= 2;
            const np = new Float32Array(maxEstVerts * 3);
            np.set(pos);
            pos = np;
            const nop = new Float32Array(maxEstVerts * 3);
            nop.set(origPos);
            origPos = nop;
          }

          const invC = 1 / crossings;
          const px = X0 + (ix + sx * invC) * h;
          const py = Y0 + (iy + sy * invC) * h;
          const pz = Z0 + (iz + sz * invC) * h;
          const o3 = vertCount * 3;
          pos[o3] = px; pos[o3 + 1] = py; pos[o3 + 2] = pz;
          origPos[o3] = X0 + (ix + 0.5) * h;
          origPos[o3 + 1] = Y0 + (iy + 0.5) * h;
          origPos[o3 + 2] = Z0 + (iz + 0.5) * h;
          cellToVert[cXY + iz] = vertCount++;
        }
      }
    }

    // Build Manifold Quads around every sign-changing internal grid edge
    let maxQuads = Math.max(65536, vertCount * 2);
    let quads = new Uint32Array(maxQuads * 4);
    let quadCount = 0;

    function pushQuad(a, b, c, d, flip) {
      if (a < 0 || b < 0 || c < 0 || d < 0) return;
      if (quadCount >= maxQuads) {
        maxQuads *= 2;
        const nq = new Uint32Array(maxQuads * 4);
        nq.set(quads);
        quads = nq;
      }
      const q4 = quadCount * 4;
      if (!flip) {
        quads[q4] = a; quads[q4 + 1] = b; quads[q4 + 2] = c; quads[q4 + 3] = d;
      } else {
        quads[q4] = a; quads[q4 + 1] = d; quads[q4 + 2] = c; quads[q4 + 3] = b;
      }
      quadCount++;
    }

    // X-aligned edges (ix, iy, iz) -> (ix+1, iy, iz)
    for (let ix = 0; ix < NX - 1; ix++) {
      const gX = ix * strideX;
      const cX = ix * cellStrideX;
      for (let iy = 1; iy < NY - 1; iy++) {
        const gXY = gX + iy * strideY;
        for (let iz = 1; iz < NZ - 1; iz++) {
          const d0 = field[gXY + iz];
          const d1 = field[gXY + strideX + iz];
          if ((d0 < 0) !== (d1 < 0)) {
            const c0 = cellToVert[cX + (iy - 1) * cellStrideY + (iz - 1)];
            const c1 = cellToVert[cX + iy * cellStrideY + (iz - 1)];
            const c2 = cellToVert[cX + iy * cellStrideY + iz];
            const c3 = cellToVert[cX + (iy - 1) * cellStrideY + iz];
            pushQuad(c0, c1, c2, c3, d0 >= 0);
          }
        }
      }
    }

    // Y-aligned edges (ix, iy, iz) -> (ix, iy+1, iz)
    for (let ix = 1; ix < NX - 1; ix++) {
      const gX = ix * strideX;
      for (let iy = 0; iy < NY - 1; iy++) {
        const gXY = gX + iy * strideY;
        for (let iz = 1; iz < NZ - 1; iz++) {
          const d0 = field[gXY + iz];
          const d1 = field[gXY + strideY + iz];
          if ((d0 < 0) !== (d1 < 0)) {
            const c0 = cellToVert[(ix - 1) * cellStrideX + iy * cellStrideY + (iz - 1)];
            const c1 = cellToVert[(ix - 1) * cellStrideX + iy * cellStrideY + iz];
            const c2 = cellToVert[ix * cellStrideX + iy * cellStrideY + iz];
            const c3 = cellToVert[ix * cellStrideX + iy * cellStrideY + (iz - 1)];
            pushQuad(c0, c1, c2, c3, d0 >= 0);
          }
        }
      }
    }

    // Z-aligned edges (ix, iy, iz) -> (ix, iy, iz+1)
    for (let ix = 1; ix < NX - 1; ix++) {
      const gX = ix * strideX;
      for (let iy = 1; iy < NY - 1; iy++) {
        const gXY = gX + iy * strideY;
        for (let iz = 0; iz < NZ - 1; iz++) {
          const d0 = field[gXY + iz];
          const d1 = field[gXY + iz + 1];
          if ((d0 < 0) !== (d1 < 0)) {
            const c0 = cellToVert[(ix - 1) * cellStrideX + (iy - 1) * cellStrideY + iz];
            const c1 = cellToVert[ix * cellStrideX + (iy - 1) * cellStrideY + iz];
            const c2 = cellToVert[ix * cellStrideX + iy * cellStrideY + iz];
            const c3 = cellToVert[(ix - 1) * cellStrideX + iy * cellStrideY + iz];
            pushQuad(c0, c1, c2, c3, d0 >= 0);
          }
        }
      }
    }

    // Tangential Laplacian Relaxation + 3-Step Exact SDF Newton-Raphson Projection
    const sumPos = new Float32Array(vertCount * 3);
    const deg = new Uint16Array(vertCount);
    const grad = [0, 0, 0];
    const maxBoxDrift = h * 0.85;
    const maxNewtonStep = h * 0.65;

    for (let relaxPass = 0; relaxPass < 2; relaxPass++) {
      sumPos.fill(0);
      deg.fill(0);
      for (let q = 0; q < quadCount; q++) {
        const q4 = q * 4;
        const v0 = quads[q4], v1 = quads[q4 + 1], v2 = quads[q4 + 2], v3 = quads[q4 + 3];
        const i0 = v0 * 3, i1 = v1 * 3, i2 = v2 * 3, i3 = v3 * 3;
        sumPos[i0] += pos[i1] + pos[i3];
        sumPos[i0 + 1] += pos[i1 + 1] + pos[i3 + 1];
        sumPos[i0 + 2] += pos[i1 + 2] + pos[i3 + 2];
        sumPos[i1] += pos[i0] + pos[i2];
        sumPos[i1 + 1] += pos[i0 + 1] + pos[i2 + 1];
        sumPos[i1 + 2] += pos[i0 + 2] + pos[i2 + 2];
        sumPos[i2] += pos[i1] + pos[i3];
        sumPos[i2 + 1] += pos[i1 + 1] + pos[i3 + 1];
        sumPos[i2 + 2] += pos[i1 + 2] + pos[i3 + 2];
        sumPos[i3] += pos[i2] + pos[i0];
        sumPos[i3 + 1] += pos[i2 + 1] + pos[i0 + 1];
        sumPos[i3 + 2] += pos[i2 + 2] + pos[i0 + 2];
        deg[v0] += 2; deg[v1] += 2; deg[v2] += 2; deg[v3] += 2;
      }

      const alpha = relaxPass === 0 ? 0.48 : 0.30;
      for (let v = 0; v < vertCount; v++) {
        const cnt = deg[v];
        if (!cnt) continue;
        const v3 = v * 3;
        let px = pos[v3], py = pos[v3 + 1], pz = pos[v3 + 2];
        let dx = (sumPos[v3] / cnt) - px;
        let dy = (sumPos[v3 + 1] / cnt) - py;
        let dz = (sumPos[v3 + 2] / cnt) - pz;

        if (relaxPass === 1) {
          // Pure tangent-plane relaxation preserves sharp ear tips & borders!
          const fCur = evalSculptureSdf(px, py, pz);
          evalSdfGradFast(px, py, pz, fCur, grad);
          const gl = Math.sqrt(grad[0] * grad[0] + grad[1] * grad[1] + grad[2] * grad[2]) || 1;
          const nx = grad[0] / gl, ny = grad[1] / gl, nz = grad[2] / gl;
          const nd = dx * nx + dy * ny + dz * nz;
          dx -= nd * nx; dy -= nd * ny; dz -= nd * nz;
        }

        px = clamp(px + dx * alpha, origPos[v3] - maxBoxDrift, origPos[v3] + maxBoxDrift);
        py = clamp(py + dy * alpha, origPos[v3 + 1] - maxBoxDrift, origPos[v3 + 1] + maxBoxDrift);
        pz = clamp(pz + dz * alpha, origPos[v3 + 2] - maxBoxDrift, origPos[v3 + 2] + maxBoxDrift);

        // Newton projection onto sdf(p) = 0
        const newtonSteps = relaxPass === 0 ? 1 : 2;
        for (let s = 0; s < newtonSteps; s++) {
          const fv = evalSculptureSdf(px, py, pz);
          if (Math.abs(fv) < 1e-5) break;
          evalSdfGradFast(px, py, pz, fv, grad);
          const g2 = Math.max(0.20, grad[0] * grad[0] + grad[1] * grad[1] + grad[2] * grad[2]);
          const step = clamp(fv / g2, -maxNewtonStep, maxNewtonStep);
          px -= step * grad[0];
          py -= step * grad[1];
          pz -= step * grad[2];
        }

        pos[v3] = px; pos[v3 + 1] = py; pos[v3 + 2] = pz;
      }
    }

    // Bake Interleaved Vertex Buffer: [px, py, pz, nx, ny, nz, cavityAO, matId]
    const vertices = new Float32Array(vertCount * 8);
    for (let v = 0; v < vertCount; v++) {
      const v3 = v * 3;
      const v8 = v * 8;
      const px = pos[v3], py = pos[v3 + 1], pz = pos[v3 + 2];
      evalSdfGrad(px, py, pz, grad);
      let gl = Math.hypot(grad[0], grad[1], grad[2]);
      let nx = 0, ny = 1, nz = 0;
      if (gl > 1e-7) {
        nx = grad[0] / gl; ny = grad[1] / gl; nz = grad[2] / gl;
      }

      // 2-scale analytical SDF ambient occlusion & crevice patina detector
      const d1 = clamp01(evalSculptureSdf(px + nx * 0.020, py + ny * 0.020, pz + nz * 0.020) / 0.020);
      const d2 = clamp01(evalSculptureSdf(px + nx * 0.075, py + ny * 0.075, pz + nz * 0.075) / 0.075);
      const ao = clamp01(0.56 * d1 + 0.44 * d2);
      const matId = evalSculptureMat(px, py, pz);

      vertices[v8] = px;
      vertices[v8 + 1] = py;
      vertices[v8 + 2] = pz;
      vertices[v8 + 3] = nx;
      vertices[v8 + 4] = ny;
      vertices[v8 + 5] = nz;
      vertices[v8 + 6] = ao;
      vertices[v8 + 7] = matId;
    }

    // Curvature-aware quad triangulation
    const indices = new Uint32Array(quadCount * 6);
    for (let q = 0; q < quadCount; q++) {
      const q4 = q * 4;
      const i0 = quads[q4], i1 = quads[q4 + 1], i2 = quads[q4 + 2], i3 = quads[q4 + 3];
      const a0 = i0 * 8 + 3, a1 = i1 * 8 + 3, a2 = i2 * 8 + 3, a3 = i3 * 8 + 3;
      const dot02 = vertices[a0] * vertices[a2] + vertices[a0 + 1] * vertices[a2 + 1] + vertices[a0 + 2] * vertices[a2 + 2];
      const dot13 = vertices[a1] * vertices[a3] + vertices[a1 + 1] * vertices[a3 + 1] + vertices[a1 + 2] * vertices[a3 + 2];
      const o6 = q * 6;
      if (dot02 >= dot13) {
        indices[o6] = i0; indices[o6 + 1] = i1; indices[o6 + 2] = i2;
        indices[o6 + 3] = i0; indices[o6 + 4] = i2; indices[o6 + 5] = i3;
      } else {
        indices[o6] = i0; indices[o6 + 1] = i1; indices[o6 + 2] = i3;
        indices[o6 + 3] = i1; indices[o6 + 4] = i2; indices[o6 + 5] = i3;
      }
    }

    return { vertices, indices, vertexCount: vertCount, triangleCount: quadCount * 2 };
  }

  // Helper to merge two [8-float stride + Uint32 indices] meshes
  function mergeMeshes(a, b) {
    const vCount = a.vertexCount + b.vertexCount;
    const vertices = new Float32Array(vCount * 8);
    vertices.set(a.vertices, 0);
    vertices.set(b.vertices, a.vertices.length);

    const indices = new Uint32Array(a.indices.length + b.indices.length);
    indices.set(a.indices, 0);
    const off = a.vertexCount;
    for (let i = 0; i < b.indices.length; i++) {
      indices[a.indices.length + i] = b.indices[i] + off;
    }
    return {
      vertices,
      indices,
      vertexCount: vCount,
      triangleCount: indices.length / 3
    };
  }

  // Analytical 36-Flute Lotus/Knurled Gilt Rotating Turntable Stand (y = -0.358 .. -0.172, matId = 4.0)
  function buildTurntableMesh(radialSegs = 144) {
    // Profile rings: [rBase, y, fluteAmp, aoBase]
    const profile = [
      [0.00, -0.358, 0.000, 0.35],
      [0.72, -0.358, 0.000, 0.38],
      [0.78, -0.352, 0.000, 0.55],
      [0.836, -0.342, 0.000, 0.88], // Lower gilt bead molding
      [0.822, -0.330, 0.004, 0.72],
      [0.822, -0.318, 0.014, 0.82], // 36-flute carved knurled zone bottom
      [0.824, -0.272, 0.015, 0.88], // 36-flute carved knurled zone mid
      [0.822, -0.226, 0.014, 0.82], // 36-flute carved knurled zone top
      [0.822, -0.214, 0.004, 0.72],
      [0.838, -0.202, 0.000, 0.92], // Upper gilt bead molding
      [0.785, -0.184, 0.000, 0.85], // Lotus cove step
      [0.715, -0.174, 0.000, 0.78], // Top deck supporting cloud terrace
      [0.00, -0.174, 0.000, 0.70]
    ];

    const rings = profile.length;
    const cols = radialSegs + 1;
    const vertCount = rings * cols;
    const vertices = new Float32Array(vertCount * 8);
    const FLUTES = 36;

    for (let j = 0; j < rings; j++) {
      const [r0, y0, amp, ao0] = profile[j];
      const jPrev = Math.max(0, j - 1);
      const jNext = Math.min(rings - 1, j + 1);
      const drProfile = profile[jNext][0] - profile[jPrev][0];
      const dyProfile = profile[jNext][1] - profile[jPrev][1];

      // Outward 2D profile normal (nr, ny) in (r, y) plane:
      // As profile goes bottom -> outer rim -> top center, tangent is (dr, dy), outward normal is (dy, -dr)
      let pnr = dyProfile;
      let pny = -drProfile;
      const pl = Math.hypot(pnr, pny) || 1;
      pnr /= pl;
      pny /= pl;

      for (let i = 0; i < cols; i++) {
        const phi = (i / radialSegs) * Math.PI * 2;
        const cp = Math.cos(phi), sp = Math.sin(phi);
        const wave = Math.cos(FLUTES * phi);
        const dWaveDPhi = -FLUTES * Math.sin(FLUTES * phi);
        const r = r0 > 0 ? r0 + amp * wave : 0;

        // Tangential flute normal perturbation
        const tangSlope = r > 0.05 ? -(amp * dWaveDPhi) / r : 0;
        let nx = pnr * cp - tangSlope * (-sp) * Math.abs(pnr);
        let ny = pny;
        let nz = pnr * sp - tangSlope * cp * Math.abs(pnr);
        const nl = Math.hypot(nx, ny, nz) || 1;
        nx /= nl; ny /= nl; nz /= nl;

        const fluteAO = amp > 0.005 ? (0.48 + 0.52 * (0.5 + 0.5 * wave)) : 1.0;
        const v8 = (j * cols + i) * 8;
        vertices[v8] = r * cp;
        vertices[v8 + 1] = y0;
        vertices[v8 + 2] = r * sp;
        vertices[v8 + 3] = nx;
        vertices[v8 + 4] = ny;
        vertices[v8 + 5] = nz;
        vertices[v8 + 6] = clamp01(ao0 * fluteAO);
        vertices[v8 + 7] = 4.0;
      }
    }

    const indices = new Uint32Array((rings - 1) * radialSegs * 6);
    let ptr = 0;
    for (let j = 0; j < rings - 1; j++) {
      for (let i = 0; i < radialSegs; i++) {
        const a = j * cols + i;
        const b = a + 1;
        const c = (j + 1) * cols + i + 1;
        const d = (j + 1) * cols + i;
        indices[ptr++] = a; indices[ptr++] = c; indices[ptr++] = b;
        indices[ptr++] = a; indices[ptr++] = d; indices[ptr++] = c;
      }
    }
    return { vertices, indices, vertexCount: vertCount, triangleCount: indices.length / 3 };
  }

  // 24 Precision Planetary Ball Bearings inside the Bearing Gap (rotates at 0.5 * theta, matId = 5.0)
  function buildBearingsMesh(ballCount = 24) {
    const latSegs = 8, lonSegs = 12;
    const vertsPerBall = (latSegs + 1) * (lonSegs + 1);
    const trisPerBall = latSegs * lonSegs * 2;
    // Plus inner dark brass bearing cage cylinder (1 ring)
    const cageCols = 64;
    const cageVerts = (cageCols + 1) * 2;
    const cageTris = cageCols * 2;

    const totalVerts = ballCount * vertsPerBall + cageVerts;
    const vertices = new Float32Array(totalVerts * 8);
    const indices = new Uint32Array((ballCount * trisPerBall + cageTris) * 3);

    const R_ORBIT = 0.752;
    const Y_ORBIT = -0.381;
    const R_BALL = 0.0205;

    let vPtr = 0;
    let iPtr = 0;

    for (let b = 0; b < ballCount; b++) {
      const baseV = vPtr;
      const az = (b / ballCount) * Math.PI * 2;
      const cx = R_ORBIT * Math.cos(az);
      const cz = R_ORBIT * Math.sin(az);

      for (let la = 0; la <= latSegs; la++) {
        const th = (la / latSegs) * Math.PI;
        const sth = Math.sin(th), cth = Math.cos(th);
        for (let lo = 0; lo <= lonSegs; lo++) {
          const ph = (lo / lonSegs) * Math.PI * 2;
          const nx = sth * Math.cos(ph);
          const ny = cth;
          const nz = sth * Math.sin(ph);
          const o8 = vPtr * 8;
          vertices[o8] = cx + R_BALL * nx;
          vertices[o8 + 1] = Y_ORBIT + R_BALL * ny;
          vertices[o8 + 2] = cz + R_BALL * nz;
          vertices[o8 + 3] = nx;
          vertices[o8 + 4] = ny;
          vertices[o8 + 5] = nz;
          vertices[o8 + 6] = clamp01(0.45 + 0.55 * Math.max(0, (nx * cx + nz * cz) / R_ORBIT));
          vertices[o8 + 7] = 5.0;
          vPtr++;
        }
      }

      const stride = lonSegs + 1;
      for (let la = 0; la < latSegs; la++) {
        for (let lo = 0; lo < lonSegs; lo++) {
          const a = baseV + la * stride + lo;
          const b1 = a + 1;
          const c = a + stride + 1;
          const d = a + stride;
          indices[iPtr++] = a; indices[iPtr++] = d; indices[iPtr++] = c;
          indices[iPtr++] = a; indices[iPtr++] = c; indices[iPtr++] = b1;
        }
      }
    }

    // Inner recessed dark gunmetal-bronze bearing cage wall at R = 0.722 (matId = 7.0 dark shadow seam)
    const cageBase = vPtr;
    for (let ring = 0; ring < 2; ring++) {
      const y = ring === 0 ? -0.405 : -0.356;
      for (let i = 0; i <= cageCols; i++) {
        const ph = (i / cageCols) * Math.PI * 2;
        const cp = Math.cos(ph), sp = Math.sin(ph);
        const o8 = vPtr * 8;
        vertices[o8] = 0.722 * cp;
        vertices[o8 + 1] = y;
        vertices[o8 + 2] = 0.722 * sp;
        vertices[o8 + 3] = cp;
        vertices[o8 + 4] = 0;
        vertices[o8 + 5] = sp;
        vertices[o8 + 6] = 0.12;
        vertices[o8 + 7] = 7.0;
        vPtr++;
      }
    }
    for (let i = 0; i < cageCols; i++) {
      const a = cageBase + i;
      const b = a + 1;
      const c = a + cageCols + 2;
      const d = a + cageCols + 1;
      indices[iPtr++] = a; indices[iPtr++] = c; indices[iPtr++] = b;
      indices[iPtr++] = a; indices[iPtr++] = d; indices[iPtr++] = c;
    }

    return { vertices, indices, vertexCount: totalVerts, triangleCount: indices.length / 3 };
  }

  // Stationary Lower Chamfered-Octagonal Oiled Black Walnut Plinth (y = -0.580 .. -0.404, matId = 6.0)
  function buildWalnutBaseMesh(radialSegs = 160) {
    // Smooth rounded octagon radial scale function
    function octScale(phi) {
      // Blend between circle (1.0) and crisp regular octagon for oiled chamfered corners
      const sector = ((phi + Math.PI / 8) % (Math.PI / 4) + (Math.PI / 4)) % (Math.PI / 4) - Math.PI / 8;
      const rOct = 0.945 / Math.cos(sector);
      // Soft corner rounding
      const cornerDist = Math.abs(sector) / (Math.PI / 8);
      const roundCut = 0.026 * Math.pow(cornerDist, 6.0);
      return rOct - roundCut;
    }

    // [rScale, y, isOctagonal, ao, matId] — recessed dark bronze bearing channel (matId = 7.0)
    const profile = [
      [0.00, -0.580, 0.0, 0.15, 6.0],
      [0.91, -0.580, 1.0, 0.25, 6.0], // Shadow reveal foot undercut
      [0.955, -0.562, 1.0, 0.72, 6.0],
      [0.950, -0.468, 1.0, 0.92, 6.0], // Main walnut octagonal vertical facet
      [0.885, -0.416, 1.0, 0.96, 6.0], // Broad oiled top chamfer
      [0.778, -0.404, 1.0, 0.65, 6.0], // Walnut deck extending cleanly under turntable overhang
      [0.772, -0.404, 0.0, 0.22, 7.0], // Recessed dark antique-bronze bearing raceway lip
      [0.764, -0.398, 0.0, 0.18, 7.0], // Dark bronze raceway outer shoulder
      [0.725, -0.408, 0.0, 0.10, 7.0], // Deep dark bearing track groove
      [0.00, -0.408, 0.0, 0.08, 7.0]
    ];

    const rings = profile.length;
    const cols = radialSegs + 1;
    const vertCount = rings * cols;
    const vertices = new Float32Array(vertCount * 8);

    for (let j = 0; j < rings; j++) {
      const [r0, y0, octMix, ao0, matId] = profile[j];
      const jPrev = Math.max(0, j - 1);
      const jNext = Math.min(rings - 1, j + 1);
      const drP = profile[jNext][0] - profile[jPrev][0];
      const dyP = profile[jNext][1] - profile[jPrev][1];
      let pnr = dyP, pny = -drP;
      const pl = Math.hypot(pnr, pny) || 1;
      pnr /= pl; pny /= pl;

      for (let i = 0; i < cols; i++) {
        const phi = (i / radialSegs) * Math.PI * 2;
        const cp = Math.cos(phi), sp = Math.sin(phi);
        const eps = 0.004;
        const sC = 1.0 + octMix * (octScale(phi) - 1.0);
        const sP = 1.0 + octMix * (octScale(phi + eps) - 1.0);
        const sM = 1.0 + octMix * (octScale(phi - eps) - 1.0);
        const r = r0 * sC;
        const drDPhi = r0 * (sP - sM) / (2 * eps);

        const tangSlope = r > 0.05 ? -drDPhi / r : 0;
        let nx = pnr * cp - tangSlope * (-sp) * Math.abs(pnr);
        let ny = pny;
        let nz = pnr * sp - tangSlope * cp * Math.abs(pnr);
        const nl = Math.hypot(nx, ny, nz) || 1;
        nx /= nl; ny /= nl; nz /= nl;

        const v8 = (j * cols + i) * 8;
        vertices[v8] = r * cp;
        vertices[v8 + 1] = y0;
        vertices[v8 + 2] = r * sp;
        vertices[v8 + 3] = nx;
        vertices[v8 + 4] = ny;
        vertices[v8 + 5] = nz;
        vertices[v8 + 6] = ao0;
        vertices[v8 + 7] = matId;
      }
    }

    const indices = new Uint32Array((rings - 1) * radialSegs * 6);
    let ptr = 0;
    for (let j = 0; j < rings - 1; j++) {
      for (let i = 0; i < radialSegs; i++) {
        const a = j * cols + i;
        const b = a + 1;
        const c = (j + 1) * cols + i + 1;
        const d = (j + 1) * cols + i;
        indices[ptr++] = a; indices[ptr++] = c; indices[ptr++] = b;
        indices[ptr++] = a; indices[ptr++] = d; indices[ptr++] = c;
      }
    }
    return { vertices, indices, vertexCount: vertCount, triangleCount: indices.length / 3 };
  }

  // Heavy Solid Bronze Flywheel + Precision Ball-Bearing Turntable Physics
  function createTurntableSim(initialAngle = HERO_ANGLE, initialOmega = 0) {
    const VISCOUS_DRAG = 0.44;    // Smooth lubricated ball-bearing viscous drag (1/s)
    const AIR_QUAD_DRAG = 0.016;  // High-speed aerodynamic drag
    const ROLLING_FRIC = 0.115;   // Rolling-element micro-friction near rest (rad/s^2)
    const MAX_OMEGA = 18.0;       // Cap at ~2.85 rev/s so visuals stay silky

    const state = {
      angle: initialAngle,
      omega: initialOmega,
      dragging: false,
      aligning: false,
      targetAlign: HERO_ANGLE
    };

    function stepFree(dt) {
      if (!Number.isFinite(dt) || dt <= 0) return;
      const clampedDt = Math.min(dt, 0.12);
      const substeps = Math.max(1, Math.ceil(clampedDt / 0.008));
      const h = clampedDt / substeps;

      for (let s = 0; s < substeps; s++) {
        if (state.aligning) {
          // Critically-damped smooth alignment spring back to HERO_ANGLE
          let diff = state.targetAlign - state.angle;
          // Wrap shortest angular path (-PI, PI]
          diff = ((diff + Math.PI) % (Math.PI * 2) + (Math.PI * 2)) % (Math.PI * 2) - Math.PI;
          const kSpring = 38.0;
          const cDamp = 12.4;
          const acc = kSpring * diff - cDamp * state.omega;
          state.omega += acc * h;
          state.angle += state.omega * h;
          if (Math.abs(diff) < 0.0008 && Math.abs(state.omega) < 0.002) {
            state.angle = state.targetAlign;
            state.omega = 0;
            state.aligning = false;
            break;
          }
          continue;
        }

        if (state.dragging) continue;

        const w = state.omega;
        if (Math.abs(w) < 1e-6) {
          state.omega = 0;
          break;
        }
        const sign = w > 0 ? 1 : -1;
        const smoothSign = Math.tanh(Math.abs(w) / 0.045) * sign;
        const acc = -VISCOUS_DRAG * w - AIR_QUAD_DRAG * w * Math.abs(w) - ROLLING_FRIC * smoothSign;
        const nextW = w + acc * h;
        if (nextW * w <= 0 || Math.abs(nextW) < 0.0025) {
          state.angle += 0.5 * w * h;
          state.omega = 0;
          break;
        }
        state.angle += 0.5 * (w + nextW) * h;
        state.omega = clamp(nextW, -MAX_OMEGA, MAX_OMEGA);
      }
    }

    function flick(deltaOmega) {
      state.aligning = false;
      state.omega = clamp(state.omega + deltaOmega, -MAX_OMEGA, MAX_OMEGA);
    }

    function restAndAlign(instant = false) {
      state.dragging = false;
      if (instant) {
        state.aligning = false;
        state.angle = HERO_ANGLE;
        state.omega = 0;
      } else {
        state.targetAlign = HERO_ANGLE;
        state.aligning = true;
      }
    }

    function isActive() {
      return state.dragging || state.aligning || Math.abs(state.omega) > 0.0005;
    }

    return { state, step: stepFree, flick, restAndAlign, isActive, MAX_OMEGA };
  }

  // Compute exact travel distance of an initial opening omega so opening spin lands right on HERO_ANGLE
  function computeGlideDisplacement(omega0) {
    const probe = createTurntableSim(0, omega0);
    for (let i = 0; i < 600 && probe.isActive(); i++) {
      probe.step(1 / 60);
    }
    return probe.state.angle;
  }

  globalThis.__giltSteedCore = {
    HERO_ANGLE,
    evalSculptureSdf,
    evalSculptureMat,
    bakeSculptureMesh,
    buildTurntableMesh,
    buildBearingsMesh,
    buildWalnutBaseMesh,
    mergeMeshes,
    createTurntableSim,
    computeGlideDisplacement
  };

  if (typeof document === 'undefined') return;

  // ============================================================================
  // PART 2: Browser Shell, Immersive Chrome, Web Audio Brass Bearing Synth &
  //         WebGL 2 Two-Pass Shadow + 24K Fire-Gilt Bronze PBR Renderer
  // ============================================================================

  const el = id => document.getElementById(id);
  const langStorageKey = 'gilt-steed.language';
  const soundStorageKey = 'gilt-steed.sound';

  const stage = el('stage');
  let __swGLCache = null;
  let __swPaceId = 0;
  function __isSwGL() {
    if (__swGLCache !== null) return __swGLCache;
    try {
      const c = document.createElement('canvas');
      const g = c.getContext('webgl2') || c.getContext('webgl');
      if (!g) { __swGLCache = true; return true; }
      const dbg = g.getExtension('WEBGL_debug_renderer_info');
      const r = String((dbg && g.getParameter(dbg.UNMASKED_RENDERER_WEBGL)) || g.getParameter(g.RENDERER) || '');
      const lose = g.getExtension('WEBGL_lose_context');
      if (lose) lose.loseContext();
      __swGLCache = /swiftshader|subzero|llvmpipe|software|basic render|warp/i.test(r);
    } catch { __swGLCache = false; }
    return __swGLCache;
  }
  function __scheduleNextTick(fn) {
    if (__isSwGL()) {
      if (!__swPaceId) {
        __swPaceId = setTimeout(() => {
          __swPaceId = 0;
          if (!document.hidden && document.visibilityState !== 'hidden' && !rafId) rafId = requestAnimationFrame(fn);
        }, 28);
      }
      return 0;
    }
    return requestAnimationFrame(fn);
  }
  const chrome = el('chrome');
  const language = el('language');
  const dialog = el('helpDialog');
  const toast = el('toast');
  const spinBtn = el('spinBtn');
  const restBtn = el('restBtn');
  const soundBtn = el('soundBtn');
  const soundState = el('soundState');
  const soundWave1 = el('soundWave1');
  const soundWave2 = el('soundWave2');
  const soundSlash = el('soundSlash');
  const fullscreenBtn = el('fullscreenBtn');
  const fullscreenLabel = el('fullscreenLabel');
  const shareBtn = el('share');

  // --- Toast (Top Layer R098) ---
  let toastTimer = 0;
  function showToast(message, durationMs = 1800) {
    if (!toast) return;
    clearTimeout(toastTimer);
    toast.textContent = String(message ?? '');
    if (typeof toast.showPopover === 'function') {
      try { if (toast.matches(':popover-open')) toast.hidePopover(); } catch {}
      try { toast.showPopover(); } catch {}
    }
    toast.classList.add('show');
    toastTimer = setTimeout(() => {
      toast.classList.remove('show');
      if (typeof toast.hidePopover === 'function') {
        try { if (toast.matches(':popover-open')) toast.hidePopover(); } catch {}
      }
    }, durationMs);
  }

  // --- Preferences & Language (R233 / R042 / R100) ---
  let choice = matchLanguage(new URLSearchParams(location.search).get('lang'));
  if (!choice) {
    try { choice = matchLanguage(localStorage.getItem(langStorageKey)); } catch {}
  }

  let soundEnabled = true;
  try {
    const savedSound = localStorage.getItem(soundStorageKey);
    if (savedSound === '0') soundEnabled = false;
    else if (savedSound === '1') soundEnabled = true;
  } catch {}

  const verText = typeof RELEASE === 'string' ? RELEASE : 'v001';
  el('version').textContent = verText;
  const dialogVersion = el('dialogVersion');
  if (dialogVersion) dialogVersion.textContent = verText;

  language.add(new Option('', 'auto'));
  for (const [code, text] of Object.entries(messages)) {
    language.add(new Option(text.name, code));
  }

  function currentLang() {
    return choice || detectLanguage(navigator.languages, navigator.language);
  }

  function isFullscreenActive() {
    return Boolean(document.fullscreenElement || document.webkitFullscreenElement);
  }

  function syncSoundUI() {
    const t = messages[currentLang()] || messages.en;
    soundBtn.setAttribute('aria-pressed', soundEnabled ? 'true' : 'false');
    soundState.dataset.text = soundEnabled ? 'soundOn' : 'soundOff';
    soundState.textContent = soundEnabled ? t.soundOn : t.soundOff;
    if (soundWave1) soundWave1.toggleAttribute('hidden', !soundEnabled);
    if (soundWave2) soundWave2.toggleAttribute('hidden', !soundEnabled);
    if (soundSlash) soundSlash.toggleAttribute('hidden', soundEnabled);
  }

  function syncFullscreenUI() {
    if (!fullscreenBtn) return;
    const supported = Boolean(document.fullscreenEnabled || document.webkitFullscreenEnabled);
    fullscreenBtn.hidden = !supported;
    if (!supported) return;
    const t = messages[currentLang()] || messages.en;
    const active = isFullscreenActive();
    fullscreenLabel.dataset.text = active ? 'fullscreenExit' : 'fullscreenEnter';
    fullscreenLabel.textContent = active ? t.fullscreenExit : t.fullscreenEnter;
  }

  function translate() {
    const code = currentLang();
    const t = messages[code] || messages.en;
    document.documentElement.lang = code;
    document.documentElement.dir = code === 'ar' ? 'rtl' : 'ltr';
    document.title = t.title;
    language.options[0].textContent = t.auto;
    language.value = choice || 'auto';
    for (const id of ['language', 'help', 'close']) {
      const node = el(id);
      if (node && t[id]) node.setAttribute('aria-label', t[id]);
    }
    if (stage && t.stageAria) stage.setAttribute('aria-label', t.stageAria);
    for (const node of document.querySelectorAll('[data-text]')) {
      const key = node.dataset.text;
      if (t[key]) node.textContent = t[key];
    }
    syncSoundUI();
    syncFullscreenUI();
    const moreApps = el('moreApps');
    if (moreApps) moreApps.setAttribute('aria-label', t.moreAppsAria);
    const fb = el('feedback');
    if (fb) {
      const params = new URLSearchParams({ app: 'gilt-steed', v: verText, lang: code });
      fb.setAttribute('href', 'https://peterkuo.github.io/webApps/feedback/?' + params.toString());
    }
  }

  language.onchange = () => {
    choice = matchLanguage(language.value);
    try {
      if (choice) localStorage.setItem(langStorageKey, choice);
      else localStorage.removeItem(langStorageKey);
    } catch {}
    if (location.protocol !== 'file:') {
      const url = new URL(location.href);
      url.searchParams.delete('lang');
      history.replaceState(null, '', url);
    }
    translate();
  };
  window.addEventListener('languagechange', () => { if (!choice) translate(); });

  // --- Immersive Auto-Fade Chrome (R243/R244 Accessible) ---
  let chromeTimer = 0;
  function canAutoHideChrome() {
    if (dialog && dialog.open) return false;
    if (chrome && chrome.contains(document.activeElement)) return false;
    return true;
  }
  function hideChrome() {
    clearTimeout(chromeTimer);
    if (!canAutoHideChrome()) return;
    chrome.classList.add('is-immersive');
  }
  function scheduleChromeHide(delayMs = 3000) {
    clearTimeout(chromeTimer);
    chromeTimer = setTimeout(() => {
      if (canAutoHideChrome()) chrome.classList.add('is-immersive');
    }, delayMs);
  }
  let stageWakeSuppressUntil = 0;
  function wakeChrome(delayMs = 3200) {
    if (chrome.classList.contains('is-immersive')) stageWakeSuppressUntil = performance.now() + 140;
    chrome.classList.remove('is-immersive');
    scheduleChromeHide(delayMs);
  }

  chrome.addEventListener('focusin', () => {
    chrome.classList.remove('is-immersive');
    clearTimeout(chromeTimer);
  });
  chrome.addEventListener('focusout', () => {
    scheduleChromeHide(3000);
  });

  const helpBtn = el('help');
  let helpOpenedByPointer = false;
  helpBtn.addEventListener('pointerdown', () => {
    helpOpenedByPointer = true;
    helpBtn.dataset.pointerOpen = '1';
    clearTimeout(chromeTimer);
    chrome.classList.remove('is-immersive');
  });
  helpBtn.addEventListener('keydown', () => {
    helpOpenedByPointer = false;
  });
  helpBtn.onclick = e => {
    if (e && e.detail > 0 && helpBtn.dataset.pointerOpen !== '1' && performance.now() < stageWakeSuppressUntil) {
      return;
    }
    delete helpBtn.dataset.pointerOpen;
    clearTimeout(chromeTimer);
    chrome.classList.remove('is-immersive');
    if (helpOpenedByPointer && document.activeElement === helpBtn) {
      helpBtn.blur();
    }
    dialog.showModal();
  };

  dialog.addEventListener('close', () => {
    const shouldBlur = helpOpenedByPointer;
    if (shouldBlur && document.activeElement === helpBtn) {
      helpBtn.blur();
    }
    helpOpenedByPointer = false;
    if (shouldBlur) {
      setTimeout(() => {
        if (document.activeElement === helpBtn) helpBtn.blur();
        scheduleChromeHide(2600);
      }, 0);
    }
    scheduleChromeHide(2600);
    requestFrame();
  });

  dialog.addEventListener('click', event => {
    if (event.target !== dialog) return;
    const r = dialog.getBoundingClientRect();
    const inside = event.clientX >= r.left && event.clientX <= r.right &&
      event.clientY >= r.top && event.clientY <= r.bottom;
    if (!inside) dialog.close();
  });

  // --- Real Photo Optical Backdrop & Framing Lock (v002) ---
  const backdrop = typeof createRealBackdrop === 'function' ? createRealBackdrop({
    slug: 'gilt-steed',
    mode: 'webgl',
    dialog,
    stageEl: stage,
    showToast,
    onChange: () => requestFrame(),
    onEnterFraming: () => hideChrome(),
    onExitFraming: () => scheduleChromeHide(2600)
  }) : null;

  // --- Procedural Web Audio Brass Ball-Bearing Resonance Synthesizer (R192 / R194) ---
  let audioCtx = null;
  let audioNodes = null;
  let audioUnlocked = false;
  let audioSuspendTimer = 0;
  let ballClickPhase = 0;
  let lastClickPerfMs = 0;

  function buildBearingAudioGraph(ctx) {
    // 2.2-second looped brown-pink rolling noise buffer
    const len = Math.floor(ctx.sampleRate * 2.2);
    const buf = ctx.createBuffer(1, len, ctx.sampleRate);
    const ch = buf.getChannelData(0);
    let brown = 0;
    let seed = 0x2468ace1;
    for (let i = 0; i < len; i++) {
      seed ^= seed << 13;
      seed ^= seed >>> 17;
      seed ^= seed << 5;
      const white = ((seed >>> 0) / 2147483648) - 1.0;
      brown = (brown + 0.045 * white) / 1.045;
      ch[i] = brown * 2.6 + white * 0.14;
    }
    // Crossfade loop seam (last 2048 samples)
    const fadeN = 2048;
    for (let i = 0; i < fadeN; i++) {
      const u = i / fadeN;
      ch[len - fadeN + i] = ch[len - fadeN + i] * (1 - u) + ch[i] * u;
    }

    const src = ctx.createBufferSource();
    src.buffer = buf;
    src.loop = true;

    // Warm bronze plinth hollow shell resonance (~230 Hz)
    const bodyFilter = ctx.createBiquadFilter();
    bodyFilter.type = 'bandpass';
    bodyFilter.frequency.value = 230;
    bodyFilter.Q.value = 3.2;

    // Precision steel-on-brass raceway shimmer (~620..1280 Hz, velocity-tracked)
    const trackFilter = ctx.createBiquadFilter();
    trackFilter.type = 'bandpass';
    trackFilter.frequency.value = 680;
    trackFilter.Q.value = 4.6;

    const bodyGain = ctx.createGain();
    bodyGain.gain.value = 0;
    const trackGain = ctx.createGain();
    trackGain.gain.value = 0;
    const masterGain = ctx.createGain();
    masterGain.gain.value = 0.85;

    src.connect(bodyFilter);
    bodyFilter.connect(bodyGain);
    bodyGain.connect(masterGain);

    src.connect(trackFilter);
    trackFilter.connect(trackGain);
    trackGain.connect(masterGain);

    masterGain.connect(ctx.destination);
    src.start();

    return { src, bodyFilter, trackFilter, bodyGain, trackGain, masterGain };
  }

  function ensureAudioUnlocked() {
    audioUnlocked = true;
    if (!soundEnabled) return null;
    const Ctx = window.AudioContext || window.webkitAudioContext;
    if (!Ctx) return null;
    if (!audioCtx) {
      try {
        audioCtx = new Ctx();
        audioNodes = buildBearingAudioGraph(audioCtx);
      } catch {
        audioCtx = null;
        audioNodes = null;
        return null;
      }
    }
    if (audioCtx.state === 'suspended') {
      audioCtx.resume().catch(() => {});
    }
    scheduleAudioIdleSuspend();
    return audioCtx;
  }

  function triggerBallMicroTick(speed) {
    if (!soundEnabled || !audioUnlocked || !audioCtx || audioCtx.state !== 'running') return;
    const nowPerf = performance.now();
    if (nowPerf - lastClickPerfMs < 15) return;
    lastClickPerfMs = nowPerf;

    const t0 = audioCtx.currentTime;
    const osc = audioCtx.createOscillator();
    const g = audioCtx.createGain();
    osc.type = 'sine';
    const baseFreq = 1620 + Math.min(900, speed * 140);
    osc.frequency.setValueAtTime(baseFreq, t0);
    osc.frequency.exponentialRampToValueAtTime(baseFreq * 0.62, t0 + 0.0045);

    // Subtle tactile ball-pass pulse: most audible at medium-slow speeds, blends into hum at high speed
    const envAmp = 0.0085 * clamp01(speed / 0.35) * (1.0 - 0.55 * clamp01((speed - 4.0) / 8.0));
    if (envAmp < 0.0005) return;
    g.gain.setValueAtTime(envAmp, t0);
    g.gain.exponentialRampToValueAtTime(0.00005, t0 + 0.0055);
    osc.connect(g);
    g.connect(audioCtx.destination);
    osc.start(t0);
    osc.stop(t0 + 0.007);
  }

  function updateBearingAudio(omegaVal, dt) {
    if (!audioCtx || !audioNodes || audioCtx.state !== 'running') return;
    const now = audioCtx.currentTime;
    if (!soundEnabled || !audioUnlocked) {
      audioNodes.bodyGain.gain.setTargetAtTime(0, now, 0.03);
      audioNodes.trackGain.gain.setTargetAtTime(0, now, 0.03);
      return;
    }
    const speed = Math.abs(omegaVal);
    const norm = clamp01(speed / 10.5);
    const bodyAmp = speed < 0.015 ? 0 : Math.min(0.16, 0.012 + Math.pow(norm, 0.72) * 0.145);
    const trackAmp = speed < 0.015 ? 0 : Math.min(0.095, 0.005 + Math.pow(norm, 0.85) * 0.088);

    audioNodes.bodyFilter.frequency.setTargetAtTime(205 + norm * 145, now, 0.04);
    audioNodes.trackFilter.frequency.setTargetAtTime(610 + norm * 780, now, 0.04);
    audioNodes.bodyGain.gain.setTargetAtTime(bodyAmp, now, 0.035);
    audioNodes.trackGain.gain.setTargetAtTime(trackAmp, now, 0.035);

    // 24 planetary balls rolling at 0.5 * omega across subtle raceway micro-facets
    if (speed > 0.05 && dt > 0 && dt < 0.15) {
      const prevFloor = Math.floor(ballClickPhase);
      ballClickPhase += speed * 0.5 * (24 / (Math.PI * 2)) * 2.0 * dt;
      if (Math.floor(ballClickPhase) > prevFloor) {
        triggerBallMicroTick(speed);
      }
    }
  }

  function silenceAndSuspendAudio(immediate = false) {
    clearTimeout(audioSuspendTimer);
    if (!audioCtx) return;
    if (audioNodes && audioCtx.state === 'running') {
      const now = audioCtx.currentTime;
      audioNodes.bodyGain.gain.setTargetAtTime(0, now, 0.015);
      audioNodes.trackGain.gain.setTargetAtTime(0, now, 0.015);
    }
    if (immediate) {
      if (audioCtx.state === 'running') audioCtx.suspend().catch(() => {});
    }
  }

  function scheduleAudioIdleSuspend() {
    clearTimeout(audioSuspendTimer);
    audioSuspendTimer = setTimeout(() => {
      if (!audioCtx || audioCtx.state !== 'running') return;
      if (!sim.isActive()) {
        silenceAndSuspendAudio(true);
      } else {
        scheduleAudioIdleSuspend();
      }
    }, 900);
  }

  // --- Initialize Flywheel Turntable Simulation ---
  const reducedMotion = typeof matchMedia === 'function' &&
    matchMedia('(prefers-reduced-motion: reduce)').matches;
  const OPENING_OMEGA = -0.85; // Gentle opening glide settling onto HERO_ANGLE (~32 deg 3/4 view)
  const openingStartAngle = reducedMotion
    ? HERO_ANGLE
    : HERO_ANGLE - computeGlideDisplacement(OPENING_OMEGA);
  const sim = createTurntableSim(openingStartAngle, reducedMotion ? 0 : OPENING_OMEGA);

  globalThis.webAppCanReload = () => !sim.state.dragging && !(backdrop && backdrop.isFraming());

  // Deterministic angle setter for automated multi-angle visual QA
  globalThis.__giltSteedSetAngle = (angleRad, omegaRad = 0) => {
    sim.state.aligning = false;
    sim.state.dragging = false;
    sim.state.angle = Number(angleRad) || 0;
    sim.state.omega = Number(omegaRad) || 0;
    renderScene();
    if (sim.isActive()) requestFrame();
  };

  // --- Dialog Controls ---
  spinBtn.onclick = () => {
    ensureAudioUnlocked();
    if (dialog && dialog.open) dialog.close();
    const dir = sim.state.omega < -0.4 ? -1 : 1;
    sim.flick(dir * 7.8);
    hideChrome();
    requestFrame();
    const t = messages[currentLang()] || messages.en;
    showToast(t.spinDone);
  };

  restBtn.onclick = () => {
    if (dialog && dialog.open) dialog.close();
    sim.restAndAlign(reducedMotion);
    requestFrame();
    const t = messages[currentLang()] || messages.en;
    showToast(t.restDone);
  };

  soundBtn.onclick = () => {
    soundEnabled = !soundEnabled;
    try { localStorage.setItem(soundStorageKey, soundEnabled ? '1' : '0'); } catch {}
    syncSoundUI();
    const t = messages[currentLang()] || messages.en;
    if (soundEnabled) {
      const ctx = ensureAudioUnlocked();
      if (ctx) {
        const chime = () => triggerBallMicroTick(2.4);
        if (ctx.state === 'running') chime();
        else ctx.resume().then(chime).catch(() => {});
      }
      showToast(t.soundToastOn);
    } else {
      silenceAndSuspendAudio(true);
      showToast(t.soundToastOff);
    }
  };

  if (fullscreenBtn) {
    syncFullscreenUI();
    fullscreenBtn.onclick = async () => {
      try {
        if (isFullscreenActive()) {
          if (document.exitFullscreen) await document.exitFullscreen();
          else if (document.webkitExitFullscreen) document.webkitExitFullscreen();
        } else {
          const root = document.documentElement;
          if (root.requestFullscreen) await root.requestFullscreen();
          else if (root.webkitRequestFullscreen) await root.webkitRequestFullscreen();
        }
      } catch {}
      syncFullscreenUI();
    };
    document.addEventListener('fullscreenchange', syncFullscreenUI);
    document.addEventListener('webkitfullscreenchange', syncFullscreenUI);
  }

  if (shareBtn) {
    shareBtn.onclick = async () => {
      const t = messages[currentLang()] || messages.en;
      const url = /^https?:$/.test(location.protocol) ? location.origin + location.pathname : '';
      const title = t.title || document.title;
      const text = t.shareText || title;
      const summary = url ? `${text} ${url}` : text;
      if (typeof navigator.share === 'function') {
        try {
          await navigator.share(url ? { title, text, url } : { title, text });
          return;
        } catch (err) {
          if (err && err.name === 'AbortError') return;
        }
      }
      if (navigator.clipboard && typeof navigator.clipboard.writeText === 'function') {
        try {
          await navigator.clipboard.writeText(summary);
          showToast(t.shareCopied);
          return;
        } catch {}
      }
      try {
        const area = document.createElement('textarea');
        area.value = summary;
        area.setAttribute('readonly', '');
        area.style.position = 'fixed';
        area.style.opacity = '0';
        document.body.append(area);
        area.select();
        const ok = document.execCommand('copy');
        area.remove();
        showToast(ok ? t.shareCopied : t.shareFailed);
      } catch {
        showToast(t.shareFailed);
      }
    };
  }

  // --- Camera Setup (Studio 85mm Medium-Telephoto Elevated Museum Perspective) ---
  let viewWidth = window.innerWidth || 1280;
  let viewHeight = window.innerHeight || 800;
  let pixelRatio = 1;

  const camState = {
    pos: [0, 1.5, 6],
    right: [1, 0, 0],
    up: [0, 1, 0],
    fwd: [0, 0, -1],
    tanHalfFov: 0.235,
    aspect: 1.6,
    viewProj: new Float32Array(16)
  };

  function mat4Multiply(out, a, b) {
    for (let c = 0; c < 4; c++) {
      const b0 = b[c * 4], b1 = b[c * 4 + 1], b2 = b[c * 4 + 2], b3 = b[c * 4 + 3];
      out[c * 4] = a[0] * b0 + a[4] * b1 + a[8] * b2 + a[12] * b3;
      out[c * 4 + 1] = a[1] * b0 + a[5] * b1 + a[9] * b2 + a[13] * b3;
      out[c * 4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
      out[c * 4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
    }
    return out;
  }

  function mat4LookAt(out, eye, target, upHint) {
    let zx = eye[0] - target[0], zy = eye[1] - target[1], zz = eye[2] - target[2];
    let zl = Math.hypot(zx, zy, zz) || 1;
    zx /= zl; zy /= zl; zz /= zl;

    let xx = upHint[1] * zz - upHint[2] * zy;
    let xy = upHint[2] * zx - upHint[0] * zz;
    let xz = upHint[0] * zy - upHint[1] * zx;
    let xl = Math.hypot(xx, xy, xz) || 1;
    xx /= xl; xy /= xl; xz /= xl;

    const yx = zy * xz - zz * xy;
    const yy = zz * xx - zx * xz;
    const yz = zx * xy - zy * xx;

    out[0] = xx; out[1] = yx; out[2] = zx; out[3] = 0;
    out[4] = xy; out[5] = yy; out[6] = zy; out[7] = 0;
    out[8] = xz; out[9] = yz; out[10] = zz; out[11] = 0;
    out[12] = -(xx * eye[0] + xy * eye[1] + xz * eye[2]);
    out[13] = -(yx * eye[0] + yy * eye[1] + yz * eye[2]);
    out[14] = -(zx * eye[0] + zy * eye[1] + zz * eye[2]);
    out[15] = 1;
    return out;
  }

  function mat4Perspective(out, tanHalfFov, aspect, near, far) {
    const f = 1.0 / tanHalfFov;
    const nf = 1.0 / (near - far);
    out.fill(0);
    out[0] = f / aspect;
    out[5] = f;
    out[10] = (far + near) * nf;
    out[11] = -1;
    out[14] = (2 * far * near) * nf;
    return out;
  }

  function mat4Ortho(out, halfW, halfH, near, far) {
    const nf = 1.0 / (near - far);
    out.fill(0);
    out[0] = 1.0 / halfW;
    out[5] = 1.0 / halfH;
    out[10] = 2.0 * nf;
    out[14] = (far + near) * nf;
    out[15] = 1.0;
    return out;
  }

  const viewMat = new Float32Array(16);
  const projMat = new Float32Array(16);

  function updateCamera() {
    const aspect = Math.max(0.25, viewWidth / Math.max(1, viewHeight));
    camState.aspect = aspect;

    // 14.8 deg elevated museum gaze so turntable rim, bearing seam & 4 legs separate cleanly
    const pitch = 14.8 * (Math.PI / 180);
    const target = [0.0, aspect < 0.75 ? 0.39 : 0.37, 0.0];
    const tanHalfFov = 0.235;
    camState.tanHalfFov = tanHalfFov;

    // Generous breathing room below octagonal walnut base & above fox/horse ears across all viewports
    const minWorldW = aspect < 0.72 ? 2.52 : aspect < 1.0 ? 2.74 : 3.06;
    const minWorldH = aspect < 0.72 ? 2.86 : 2.78;
    const distForH = (minWorldH * 0.5) / tanHalfFov;
    const distForW = (minWorldW * 0.5) / (tanHalfFov * aspect);
    const dist = Math.max(distForH, distForW);

    const eye = [
      target[0],
      target[1] + Math.sin(pitch) * dist,
      target[2] + Math.cos(pitch) * dist
    ];
    camState.pos = eye;

    mat4LookAt(viewMat, eye, target, [0, 1, 0]);
    mat4Perspective(projMat, tanHalfFov, aspect, 0.4, 24.0);
    mat4Multiply(camState.viewProj, projMat, viewMat);

    camState.right = [viewMat[0], viewMat[4], viewMat[8]];
    camState.up = [viewMat[1], viewMat[5], viewMat[9]];
    camState.fwd = [-viewMat[2], -viewMat[6], -viewMat[10]];
  }

  function worldToScreen(wx, wy, wz) {
    const dx = wx - camState.pos[0];
    const dy = wy - camState.pos[1];
    const dz = wz - camState.pos[2];
    const zCam = dx * camState.fwd[0] + dy * camState.fwd[1] + dz * camState.fwd[2];
    const xCam = dx * camState.right[0] + dy * camState.right[1] + dz * camState.right[2];
    const yCam = dx * camState.up[0] + dy * camState.up[1] + dz * camState.up[2];
    const scale = viewHeight / (2.0 * camState.tanHalfFov * Math.max(0.2, zCam));
    return [
      viewWidth * 0.5 + xCam * scale,
      viewHeight * 0.5 - yCam * scale,
      scale
    ];
  }

  // Check if pointer hits the lower rotating stand or the gilt sculpture (generous thumb hit zone!)
  function isOnStandOrSculpture(clientX, clientY) {
    const rect = stage.getBoundingClientRect();
    const [ox, oy] = backdrop ? backdrop.toObjectClient(clientX, clientY, rect) : [clientX, clientY];
    const px = ox - rect.left;
    const py = oy - rect.top;
    const poseScale = (backdrop && backdrop.isActive()) ? Math.max(0.25, backdrop.getPose().objScale || 1) : 1;

    // 1. Wide ergonomic hit zone around the lower knurled gilt rotating stand (y = -0.28, R = 0.88)
    const [standX, standY, standScale] = worldToScreen(0, -0.28, 0);
    const standHalfW = 0.96 * standScale + 26 / poseScale;
    const standHalfH = 0.34 * standScale + 24 / poseScale;
    if (Math.abs(px - standX) <= standHalfW && Math.abs(py - standY) <= standHalfH) {
      return 'stand';
    }

    // 2. Sculpture body envelope (y = 0.58, R = 0.86)
    const [bodyX, bodyY, bodyScale] = worldToScreen(0, 0.58, 0);
    const bodyHalfW = 0.88 * bodyScale + 18 / poseScale;
    const bodyHalfH = 0.92 * bodyScale + 18 / poseScale;
    if (Math.abs(px - bodyX) <= bodyHalfW && Math.abs(py - bodyY) <= bodyHalfH) {
      return 'sculpture';
    }

    return '';
  }

  // --- Tactile Pointer, Wheel & Keyboard Turntable Interaction ---
  let activeDrag = null;

  stage.addEventListener('pointerdown', event => {
    if (event.button !== undefined && event.button !== 0) return;
    ensureAudioUnlocked();

    const zone = isOnStandOrSculpture(event.clientX, event.clientY);
    const now = performance.now();
    if (zone) {
      event.preventDefault();
      try { stage.setPointerCapture(event.pointerId); } catch {}
      sim.state.aligning = false;
      sim.state.dragging = true;
      // Pressing down immediately steadies the bronze flywheel under your finger
      sim.state.omega *= 0.12;
      const [, , standScale] = worldToScreen(0, -0.26, 0);
      const poseScale = (backdrop && backdrop.isActive()) ? Math.max(0.25, backdrop.getPose().objScale || 1) : 1;
      // Horizontal drag sensitivity calibrated so dragging across the stand diameter rotates ~120 deg (natural 1:1 rim travel!)
      const radPerPx = 1.0 / Math.max(55, 0.76 * standScale * poseScale);
      activeDrag = {
        pointerId: event.pointerId,
        interactive: true,
        radPerPx,
        startX: event.clientX,
        startY: event.clientY,
        lastX: event.clientX,
        lastTime: now,
        velSamples: [],
        moved: false,
        downAt: now
      };
      stage.classList.add('is-dragging');
      hideChrome();
      requestFrame();
    } else {
      activeDrag = {
        pointerId: event.pointerId,
        interactive: false,
        startX: event.clientX,
        startY: event.clientY,
        moved: false,
        downAt: now
      };
    }
  });

  stage.addEventListener('pointermove', event => {
    if (event.pointerType === 'mouse' && !activeDrag && event.clientY < 68) {
      wakeChrome(3200);
    }
    if (!activeDrag || activeDrag.pointerId !== event.pointerId) return;

    const totalMove = Math.hypot(event.clientX - activeDrag.startX, event.clientY - activeDrag.startY);
    if (totalMove > 6) activeDrag.moved = true;
    if (!activeDrag.interactive) return;

    const now = performance.now();
    const dx = event.clientX - activeDrag.lastX;
    const dt = Math.max(0.001, (now - activeDrag.lastTime) / 1000);
    // Dragging right (+dx) rotates front of stand rightward (+worldX => dAngle = -dx * radPerPx? Wait:
    // Let's check front-of-turntable direction!
    // Point on front rim closest to camera is local (x = sin(theta)*R, z = cos(theta)*R) or let's verify:
    // World transform: worldX = x * cos(theta) - z * sin(theta), worldZ = x * sin(theta) + z * cos(theta).
    // At front rim facing camera (worldZ = +R, worldX = 0):
    // When theta increases by +dTheta: d(worldX)/dTheta = -x*sin(theta) - z*cos(theta) = -worldZ = -R!
    // Look! At the front rim facing the viewer (worldZ > 0), d(worldX)/dTheta = -R!
    // So when the user swipes RIGHT (+dx > 0) across the front of the stand, worldX of the front rim MUST move RIGHT (+dx > 0), which requires dTheta = -dx * radPerPx!
    // Wait: let's double check! If worldX = x*cos(theta) + z*sin(theta) and worldZ = -x*sin(theta) + z*cos(theta) (standard OpenGL right-hand Y-up rotation +theta!), then at front rim (worldZ = +R):
    // d(worldX)/dTheta = -x*sin(theta) + z*cos(theta) = +worldZ = +R!!
    // YES!! Using standard right-handed Y-axis rotation:
    //   worldX =  x * cos(theta) + z * sin(theta)
    //   worldZ = -x * sin(theta) + z * cos(theta)
    // Check all angles with standard right-handed Y rotation:
    // - theta = 0 deg:   worldX = x (horse head +x points RIGHT), worldZ = z (+z flank faces camera) -> Pure Side Profile!
    // - theta = -35 deg? Wait: at theta = -35 deg, sin(-35) < 0, so horse head (+x) has worldZ = -x * sin(-35) = +0.574 x (TOWARD camera!).
    //   Whereas if we define render rotation angle `phi = -theta` or use `worldX = x * cos(theta) - z * sin(theta), worldZ = x * sin(theta) + z * cos(theta)`:
    //   With `worldX = x * cos(theta) - z * sin(theta), worldZ = x * sin(theta) + z * cos(theta)`:
    //   - theta = 0 deg:  horse head (+x) points RIGHT, +z flank faces camera.
    //   - theta = +35 deg: horse head (+x) turns 35 deg TOWARD camera (+worldZ)!
    //   - theta = +90 deg: horse head (+x) faces STRAIGHT AT camera (+worldZ)!
    //   - Front rim (worldZ = +R) moves RIGHT (+worldX) when `dTheta = -dx * radPerPx`!
    // Let's verify: if horse is at theta = 0 (facing right) and you grab the front of the stand and pull LEFT (dx < 0), the front of the stand moves LEFT, turning the horse's head (on the right) TOWARD you (theta goes from 0 -> +35 -> +90 deg)!
    // And if you push the front of the stand RIGHT (dx > 0), the front of the stand moves RIGHT, turning the horse's head away and bringing the horse's tail toward you!
    // That is 100% physically faithful 1:1 finger-to-rim kinematics!!
    const dAngle = -dx * activeDrag.radPerPx;
    sim.state.angle += dAngle;

    const instOmega = clamp(dAngle / dt, -sim.MAX_OMEGA, sim.MAX_OMEGA);
    sim.state.omega = instOmega;
    activeDrag.velSamples.push({ t: now, w: instOmega });
    while (activeDrag.velSamples.length > 6 || (activeDrag.velSamples.length > 1 && now - activeDrag.velSamples[0].t > 95)) {
      activeDrag.velSamples.shift();
    }
    activeDrag.lastX = event.clientX;
    activeDrag.lastTime = now;
    requestFrame();
  });

  function endPointer(event, cancelled = false) {
    if (!activeDrag || activeDrag.pointerId !== event.pointerId) return;
    const drag = activeDrag;
    activeDrag = null;

    if (drag.interactive) {
      sim.state.dragging = false;
      stage.classList.remove('is-dragging');
      const now = performance.now();
      if (!cancelled && now - drag.lastTime < 85 && drag.velSamples.length > 0) {
        let sumW = 0, wWeight = 0;
        for (let i = 0; i < drag.velSamples.length; i++) {
          const wt = i + 1;
          sumW += drag.velSamples[i].w * wt;
          wWeight += wt;
        }
        const releaseW = sumW / wWeight;
        sim.state.omega = Math.abs(releaseW) > 0.08 ? clamp(releaseW * 1.08, -sim.MAX_OMEGA, sim.MAX_OMEGA) : 0;
      } else {
        sim.state.omega = 0;
      }
      scheduleAudioIdleSuspend();
      requestFrame();
    } else if (!cancelled && !drag.moved && performance.now() - drag.downAt < 360) {
      if (chrome.classList.contains('is-immersive')) {
        wakeChrome(3500);
      } else {
        hideChrome();
      }
    }
  }

  stage.addEventListener('pointerup', event => endPointer(event, false));
  stage.addEventListener('pointercancel', event => endPointer(event, true));

  // Mouse wheel / trackpad horizontal or vertical scroll spins the turntable smoothly
  stage.addEventListener('wheel', event => {
    event.preventDefault();
    ensureAudioUnlocked();
    const dominant = Math.abs(event.deltaX) > Math.abs(event.deltaY) ? event.deltaX : event.deltaY;
    sim.flick(clamp(dominant * 0.014, -4.5, 4.5));
    hideChrome();
    requestFrame();
  }, { passive: false });

  // Capture-phase keyboard controls (wakes #chrome before Tab traversal + keyboard turntable play)
  window.addEventListener('keydown', event => {
    if (event.key === 'Tab') {
      chrome.classList.remove('is-immersive');
      scheduleChromeHide(4500);
      return;
    }
    if (event.ctrlKey || event.metaKey || event.altKey) return;
    if (dialog && dialog.open) return;

    const activeTag = document.activeElement ? document.activeElement.tagName : '';
    const inControl = activeTag === 'BUTTON' || activeTag === 'SELECT' || activeTag === 'INPUT';

    if (event.key === '?' || (event.key === '/' && event.shiftKey)) {
      event.preventDefault();
      wakeChrome();
      dialog.showModal();
      return;
    }
    if (event.key === 'Escape') {
      wakeChrome(3800);
      return;
    }
    if (event.key === 'm' || event.key === 'M') {
      event.preventDefault();
      soundBtn.click();
      return;
    }
    if (event.key === 'r' || event.key === 'R') {
      event.preventDefault();
      restBtn.click();
      return;
    }
    if ((event.key === ' ' || event.key === 'Enter') && !inControl) {
      event.preventDefault();
      ensureAudioUnlocked();
      sim.flick(6.8);
      hideChrome();
      requestFrame();
      return;
    }
    if (['1', '2', '3'].includes(event.key) && !inControl) {
      event.preventDefault();
      ensureAudioUnlocked();
      const boost = Number(event.key) * 4.2;
      sim.flick(boost);
      hideChrome();
      requestFrame();
      return;
    }
    if (event.key === 'ArrowLeft' && !inControl) {
      event.preventDefault();
      ensureAudioUnlocked();
      sim.flick(1.65);
      requestFrame();
      return;
    }
    if (event.key === 'ArrowRight' && !inControl) {
      event.preventDefault();
      ensureAudioUnlocked();
      sim.flick(-1.65);
      requestFrame();
    }
  }, { capture: true });

  // --- Bake High-Resolution Smooth Sculpture & Turntable Meshes Once at Startup ---
  const sculptureMesh = bakeSculptureMesh(0.0155);
  const turntableMesh = buildTurntableMesh(144);
  const rotatingCombinedMesh = mergeMeshes(sculptureMesh, turntableMesh);
  const bearingsMesh = buildBearingsMesh(24);
  const walnutBaseMesh = buildWalnutBaseMesh(160);

  // --- WebGL 2 Two-Pass Shadow + 24K Fire-Gilt Bronze PBR Renderer ---
  const SHADOW_RES = 512;
  const KEY_LIGHT_DIR = (() => {
    const lx = -0.38, ly = 0.81, lz = 0.445;
    const l = Math.hypot(lx, ly, lz);
    return [lx / l, ly / l, lz / l];
  })();

  const lightViewMat = new Float32Array(16);
  const lightProjMat = new Float32Array(16);
  const lightVP = new Float32Array(16);
  {
    const center = [0.0, 0.44, 0.0];
    const lightEye = [
      center[0] + KEY_LIGHT_DIR[0] * 4.5,
      center[1] + KEY_LIGHT_DIR[1] * 4.5,
      center[2] + KEY_LIGHT_DIR[2] * 4.5
    ];
    mat4LookAt(lightViewMat, lightEye, center, [0, 1, 0]);
    mat4Ortho(lightProjMat, 1.48, 1.48, 0.8, 8.5);
    mat4Multiply(lightVP, lightProjMat, lightViewMat);
  }

  const SHADOW_VERT = `#version 300 es
  layout(location = 0) in vec3 aPos;
  uniform mat4 uLightVP;
  uniform vec2 uRotCS;
  void main() {
    vec3 wp = vec3(
      aPos.x * uRotCS.x - aPos.z * uRotCS.y,
      aPos.y,
      aPos.x * uRotCS.y + aPos.z * uRotCS.x
    );
    gl_Position = uLightVP * vec4(wp, 1.0);
  }`;

  const SHADOW_FRAG = `#version 300 es
  precision highp float;
  void main() {}`;

  const DESK_VERT = `#version 300 es
  const vec2 POS[3] = vec2[3](
    vec2(-1.0, -1.0),
    vec2( 3.0, -1.0),
    vec2(-1.0,  3.0)
  );
  void main() {
    gl_Position = vec4(POS[gl_VertexID], 0.0, 1.0);
  }`;

  const DESK_FRAG = `#version 300 es
  precision highp float;
  uniform vec2 uRes;
  uniform vec3 uCamPos;
  uniform vec3 uCamRight;
  uniform vec3 uCamUp;
  uniform vec3 uCamFwd;
  uniform float uTanHalfFov;
  uniform mat4 uLightVP;
  uniform sampler2D uShadowTex;
  uniform int uHasBg;
  uniform sampler2D uBgSharp;
  uniform sampler2D uBgBlur;
  uniform float uBgBlurAmt;
  uniform vec4 uBgUv;
  uniform vec4 uObjTrans;

  out vec4 fragColor;

  const float Y_DESK = -0.580;

  float hash12(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
  }

  vec3 sampleRealBg(vec2 suv, float extraBlur) {
    vec2 iuv = clamp(suv * uBgUv.xy + uBgUv.zw, 0.001, 0.999);
    vec3 s = texture(uBgSharp, iuv).rgb;
    vec3 b = texture(uBgBlur, iuv).rgb;
    return mix(s, b, clamp(uBgBlurAmt + extraBlur, 0.0, 1.0));
  }

  float sampleDeskShadow(vec3 wp) {
    vec4 sc = uLightVP * vec4(wp, 1.0);
    vec3 ndc = sc.xyz / sc.w;
    vec2 uv = ndc.xy * 0.5 + 0.5;
    float curZ = ndc.z * 0.5 + 0.5;
    if (uv.x < 0.01 || uv.x > 0.99 || uv.y < 0.01 || uv.y > 0.99 || curZ > 0.995) return 1.0;

    const vec2 POISSON[12] = vec2[12](
      vec2(-0.326, -0.406), vec2(-0.840, -0.074), vec2(-0.696,  0.457),
      vec2(-0.203,  0.621), vec2( 0.962, -0.195), vec2( 0.473, -0.480),
      vec2( 0.519,  0.767), vec2( 0.185, -0.893), vec2( 0.507,  0.064),
      vec2( 0.896,  0.412), vec2(-0.322, -0.933), vec2(-0.792, -0.598)
    );
    float vis = 0.0;
    float spread = 0.0085;
    for (int i = 0; i < 12; i++) {
      float occZ = texture(uShadowTex, uv + POISSON[i] * spread).r;
      vis += (curZ - 0.0035 <= occZ) ? 1.0 : 0.0;
    }
    return mix(0.46, 1.0, vis / 12.0);
  }

  vec3 acesTonemap(vec3 x) {
    const float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
  }

  void main() {
    float objScale = max(0.25, uObjTrans.z);
    vec2 objFrag = (gl_FragCoord.xy - (vec2(0.5) + uObjTrans.xy) * uRes) / objScale + 0.5 * uRes;
    vec2 uv = (objFrag - 0.5 * uRes) / uRes.y;
    vec3 rd = normalize(uCamFwd + (uv.x * 2.0 * uTanHalfFov) * uCamRight + (uv.y * 2.0 * uTanHalfFov) * uCamUp);

    if (uHasBg == 1) {
      // Bypass tonemap + gamma on real photo backdrop so colors stay true and far edges have 100% zero boundary!
      vec2 screenUV = gl_FragCoord.xy / uRes;
      vec3 realBg = sampleRealBg(screenUV, 0.0);
      if (rd.y < -0.001) {
        float t = (Y_DESK - uCamPos.y) / rd.y;
        if (t > 0.05 && t < 32.0) {
          vec3 wp = uCamPos + rd * t;
          float r = length(wp.xz);
          float underAO = mix(0.10, 1.0, smoothstep(0.86, 1.06, r));
          float castSh = sampleDeskShadow(wp);
          float fade = smoothstep(2.0, 5.6, r);
          float occ = mix(underAO * castSh, 1.0, fade);
          vec3 goldWarm = vec3(0.065, 0.044, 0.014) * exp(-max(0.0, r - 0.85) * 2.0) * (1.0 - fade);
          realBg = clamp(realBg * mix(1.0, occ, 0.93) + realBg * goldWarm, 0.0, 1.0);
        }
      }
      float dither = (hash12(gl_FragCoord.xy) - 0.5) / 255.0;
      fragColor = vec4(clamp(realBg + dither, 0.0, 1.0), 1.0);
      return;
    }

    vec2 screenNorm = (gl_FragCoord.xy / uRes) - vec2(0.5, 0.54);
    float vig = clamp(length(screenNorm * vec2(0.95, 1.06)), 0.0, 1.0);
    // Museum warm stone-linen backdrop with subtle golden studio pool behind the sculpture
    vec3 sweepCol = mix(vec3(0.54, 0.505, 0.46), vec3(0.30, 0.28, 0.255), smoothstep(0.04, 0.94, vig));

    vec3 col = sweepCol;
    if (rd.y < -0.001) {
      float t = (Y_DESK - uCamPos.y) / rd.y;
      if (t > 0.05 && t < 32.0) {
        vec3 wp = uCamPos + rd * t;
        float r = length(wp.xz);
        // Tight contact crevice AO directly beneath octagonal walnut plinth (R ~ 0.93)
        float underAO = mix(0.10, 1.0, smoothstep(0.86, 1.06, r));
        float softBounce = 1.0 + 0.09 * exp(-max(0.0, r - 0.85) * 1.8);
        float castSh = sampleDeskShadow(wp);
        float grain = (hash12(floor(wp.xz * 240.0)) - 0.5) * 0.011;
        vec3 deskLit = (sweepCol * softBounce + grain) * underAO * castSh;
        col = mix(deskLit, sweepCol, smoothstep(2.0, 6.2, r));
      }
    }

    col = pow(acesTonemap(col), vec3(1.0 / 2.2));
    fragColor = vec4(col, 1.0);
  }`;

  const MESH_VERT = `#version 300 es
  layout(location = 0) in vec3 aPos;
  layout(location = 1) in vec3 aNorm;
  layout(location = 2) in vec2 aAoMat;

  uniform mat4 uViewProj;
  uniform mat4 uLightVP;
  uniform vec2 uRotCS;
  uniform vec4 uObjTrans;

  out vec3 vLocalPos;
  out vec3 vLocalNorm;
  out vec3 vWorldPos;
  out vec3 vWorldNorm;
  out float vCavityAO;
  out float vMatId;
  out vec4 vShadowCoord;

  void main() {
    vec3 wp = vec3(
      aPos.x * uRotCS.x - aPos.z * uRotCS.y,
      aPos.y,
      aPos.x * uRotCS.y + aPos.z * uRotCS.x
    );
    vec3 wn = normalize(vec3(
      aNorm.x * uRotCS.x - aNorm.z * uRotCS.y,
      aNorm.y,
      aNorm.x * uRotCS.y + aNorm.z * uRotCS.x
    ));
    vLocalPos = aPos;
    vLocalNorm = aNorm;
    vWorldPos = wp;
    vWorldNorm = wn;
    vCavityAO = aAoMat.x;
    vMatId = aAoMat.y;
    vShadowCoord = uLightVP * vec4(wp + wn * 0.004, 1.0);
    vec4 clip = uViewProj * vec4(wp, 1.0);
    float objScale = max(0.25, uObjTrans.z);
    clip.xy = clip.xy * objScale + uObjTrans.xy * 2.0 * clip.w;
    gl_Position = clip;
  }`;

  const MESH_FRAG = `#version 300 es
  precision highp float;

  in vec3 vLocalPos;
  in vec3 vLocalNorm;
  in vec3 vWorldPos;
  in vec3 vWorldNorm;
  in float vCavityAO;
  in float vMatId;
  in vec4 vShadowCoord;

  uniform vec3 uCamPos;
  uniform vec3 uCamRight;
  uniform vec3 uCamUp;
  uniform vec3 uKeyLight;
  uniform vec2 uRotCS;
  uniform sampler2D uShadowTex;
  uniform int uHasBg;
  uniform sampler2D uBgSharp;
  uniform sampler2D uBgBlur;
  uniform float uBgBlurAmt;
  uniform vec4 uBgUv;
  uniform vec3 uEnvAvg;
  uniform vec3 uEnvTop;
  uniform vec3 uEnvBot;

  out vec4 fragColor;

  float hash13(vec3 p3) {
    p3 = fract(p3 * 0.1031);
    p3 += dot(p3, p3.zyx + 31.32);
    return fract((p3.x + p3.y) * p3.z);
  }

  float vnoise3(vec3 x) {
    vec3 i = floor(x);
    vec3 f = fract(x);
    f = f * f * (3.0 - 2.0 * f);
    return mix(
      mix(mix(hash13(i + vec3(0,0,0)), hash13(i + vec3(1,0,0)), f.x),
          mix(hash13(i + vec3(0,1,0)), hash13(i + vec3(1,1,0)), f.x), f.y),
      mix(mix(hash13(i + vec3(0,0,1)), hash13(i + vec3(1,0,1)), f.x),
          mix(hash13(i + vec3(0,1,1)), hash13(i + vec3(1,1,1)), f.x), f.y),
      f.z
    );
  }

  vec3 rotateLocalToWorld(vec3 v) {
    return vec3(
      v.x * uRotCS.x - v.z * uRotCS.y,
      v.y,
      v.x * uRotCS.y + v.z * uRotCS.x
    );
  }

  // Fixed Museum Photography Studio Softbox HDR Environment (or Real Photo Optical Reflection!)
  // Positioned off-zenith so horizontal decks retain rich 24K imperial gold modeling while vertical muscles gleam!
  vec3 evalStudioEnv(vec3 rd, float rough) {
    float up = clamp(rd.y * 0.5 + 0.5, 0.0, 1.0);
    // High-contrast dark-walled museum gallery room for weighty solid 24K fire-gilt bronze reflections
    vec3 sky = mix(vec3(0.09, 0.082, 0.074), vec3(0.46, 0.43, 0.38), smoothstep(0.38, 0.92, up));
    sky = mix(vec3(0.30, 0.24, 0.16), sky, smoothstep(0.10, 0.42, up));
    float negFill = exp(-pow((rd.y + 0.02) * 6.2, 2.0));
    sky *= (1.0 - 0.70 * negFill);

    float blur = mix(0.07, 0.44, rough);
    vec3 softboxLights = vec3(0.0);

    // 1. Primary Front-Left-High Studio Softbox (shifted off zenith so flat N=(0,1,0) decks glow rich gold, never blown cream)
    if (rd.y > 0.04) {
      vec2 uvTop = rd.xz / max(0.14, rd.y);
      vec2 sb = abs(uvTop - vec2(-0.56, 0.58)) - vec2(0.58, 0.42);
      float mask = 1.0 - smoothstep(-0.04, blur, max(sb.x, sb.y));
      softboxLights += vec3(2.85, 2.68, 2.40) * mask;
    }

    // 2. Right & Left Vertical Rim Stripboxes (catch arched neck, fox ears, legs & 36-flute knurled stand!)
    float vBand = smoothstep(-0.48, -0.12, rd.y) * (1.0 - smoothstep(0.50, 0.86, rd.y));
    float rightAz = smoothstep(0.73 - blur * 0.4, 0.94, dot(normalize(rd.xz + vec2(1e-5)), normalize(vec2(0.82, 0.57))));
    float leftAz = smoothstep(0.75 - blur * 0.4, 0.95, dot(normalize(rd.xz + vec2(1e-5)), normalize(vec2(-0.84, 0.54))));
    softboxLights += vec3(2.15, 2.02, 1.80) * vBand * rightAz;
    softboxLights += vec3(1.55, 1.52, 1.48) * vBand * leftAz;

    // 3. Back-top warm museum kicker
    float backRim = smoothstep(0.76 - blur * 0.3, 0.95, dot(rd, normalize(vec3(0.28, 0.58, -0.76))));
    softboxLights += vec3(1.75, 1.50, 1.12) * backRim;

    if (uHasBg == 1) {
      float rx = dot(rd, uCamRight);
      float ry = dot(rd, uCamUp);
      vec2 ruv = clamp(vec2(0.5 + 0.44 * rx, 0.5 + 0.44 * ry), 0.02, 0.98);
      vec2 envUv = clamp(ruv * uBgUv.xy + uBgUv.zw, 0.002, 0.998);
      float blurMix = clamp(0.45 + rough * 1.15, 0.35, 0.96);
      vec3 photoSrgb = mix(texture(uBgSharp, envUv).rgb, texture(uBgBlur, envUv).rgb, blurMix);
      vec3 photoLin = pow(max(photoSrgb, vec3(0.0)), vec3(2.2)) * 1.48;
      vec3 envTint = mix(vec3(1.0), clamp(pow(max(uEnvAvg, vec3(0.08)), vec3(2.2)) * 2.4 + uEnvTop * 0.16 + uEnvBot * 0.10, 0.62, 1.48), 0.30);
      return photoLin * envTint + softboxLights * 0.44;
    }

    return sky + softboxLights;
  }

  // Tang Auspicious Cloud-Scroll & Key-Fret Brocade Relief Heightfield on Saddle Blanket
  float evalSaddleBrocadeHeight(vec3 p) {
    // Border frame distance around saddle skirt
    float u = (p.x - 0.018) * 34.0;
    float v = (p.y - 0.60) * 34.0 + abs(p.z) * 18.0;
    // Interlocking cloud-scroll + ruyi spiral motif
    float s1 = sin(u * 1.35 + cos(v * 1.35) * 1.4);
    float s2 = cos(v * 1.35 - sin(u * 1.35) * 1.4);
    float scroll = smoothstep(-0.15, 0.45, s1 * s2);
    // Fine woven silk-bronze ground crosshatch
    float weave = 0.14 * sin(u * 6.5) * sin(v * 6.5);
    return scroll * 0.85 + weave;
  }

  float sampleSelfShadow(vec4 sc, float ndl) {
    vec3 ndc = sc.xyz / sc.w;
    vec2 uv = ndc.xy * 0.5 + 0.5;
    float curZ = ndc.z * 0.5 + 0.5;
    if (uv.x < 0.01 || uv.x > 0.99 || uv.y < 0.01 || uv.y > 0.99 || curZ > 0.995) return 1.0;

    const vec2 POISSON[8] = vec2[8](
      vec2(-0.326, -0.406), vec2(-0.696,  0.457), vec2( 0.962, -0.195), vec2( 0.473, -0.480),
      vec2( 0.519,  0.767), vec2( 0.185, -0.893), vec2(-0.322, -0.933), vec2(-0.792, -0.598)
    );
    float bias = mix(0.0045, 0.0018, clamp(ndl, 0.0, 1.0));
    float vis = 0.0;
    for (int i = 0; i < 8; i++) {
      float occZ = texture(uShadowTex, uv + POISSON[i] * 0.0032).r;
      vis += (curZ - bias <= occZ) ? 1.0 : 0.0;
    }
    return vis / 8.0;
  }

  // Authentic Complex-IOR 24K Fire-Gilt Gold Fresnel (Lazanyi-Schlick Warm Amber Edge Dip!)
  vec3 fresnelFireGilt(float cosTheta, vec3 f0, vec3 edgeTint) {
    float t = clamp(1.0 - cosTheta, 0.0, 1.0);
    float t5 = t * t * t * t * t;
    // Complex-IOR gold dips slightly warm amber around 68-78 deg before grazing specular rise
    float dip = t * (1.0 - t) * (1.0 - t) * 2.2;
    return clamp(mix(f0, vec3(1.0, 0.97, 0.88), t5) - edgeTint * dip, 0.0, 1.0);
  }

  vec3 acesTonemap(vec3 x) {
    const float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
  }

  void main() {
    vec3 V = normalize(uCamPos - vWorldPos);
    vec3 N = normalize(vWorldNorm);
    float ao = clamp(vCavityAO, 0.0, 1.0);

    // ------------------------------------------------------------------------
    // Material 7.0: Recessed Dark Antique-Bronze / Gunmetal Ball-Bearing Seam
    // ------------------------------------------------------------------------
    if (vMatId > 6.5) {
      float ndl = max(0.0, dot(N, uKeyLight));
      vec3 R = reflect(-V, N);
      vec3 envCol = evalStudioEnv(R, 0.42);
      vec3 seamCol = vec3(0.048, 0.033, 0.018) * (0.35 + 0.65 * ndl) + envCol * vec3(0.14, 0.10, 0.05) * ao;
      seamCol = pow(acesTonemap(seamCol), vec3(1.0 / 2.2));
      fragColor = vec4(seamCol, 1.0);
      return;
    }

    // ------------------------------------------------------------------------
    // Material 6.0: Stationary Lower Oiled American Black Walnut Plinth
    // ------------------------------------------------------------------------
    if (vMatId > 5.5) {
      vec3 lp = vLocalPos;
      float n1 = vnoise3(lp * vec3(2.1, 8.5, 5.4));
      float n2 = vnoise3(lp * vec3(6.2, 24.0, 18.0));
      float fiber = vnoise3(lp * vec3(4.0, 95.0, 90.0));
      float arch = (lp.x * lp.x) * 0.28 + sin(lp.x * 2.1 + n1 * 1.8) * 0.14;
      vec2 rc = vec2(lp.y * 3.8 + 1.9, (lp.z - 0.65) * 1.2 + arch) + 0.18 * n1 + 0.05 * n2;
      float rings = 0.5 + 0.5 * sin(length(rc) * 26.0 + n1 * 3.6);
      float pores = smoothstep(0.66, 0.95, fiber);

      vec3 darkHeart = vec3(0.044, 0.024, 0.014);
      vec3 richWalnut = vec3(0.098, 0.055, 0.031);
      vec3 warmVein = vec3(0.138, 0.080, 0.045);
      vec3 alb = mix(darkHeart, richWalnut, smoothstep(0.12, 0.76, rings));
      alb = mix(alb, warmVein, smoothstep(0.72, 0.98, rings) * 0.52);
      alb *= (1.0 - 0.38 * pores);

      float rough = mix(0.22, 0.38, pores);
      float ndl = max(0.0, dot(N, uKeyLight));
      float sh = sampleSelfShadow(vShadowCoord, ndl);
      float diff = ndl * sh * 0.95 + (0.28 + 0.24 * clamp(N.y * 0.5 + 0.5, 0.0, 1.0)) * ao;

      vec3 R = reflect(-V, N);
      float ndv = max(0.0, dot(N, V));
      float clearFres = 0.035 + 0.18 * pow(1.0 - ndv, 5.0);
      vec3 envCol = evalStudioEnv(R, rough);
      vec3 H = normalize(uKeyLight + V);
      float spec = pow(max(0.0, dot(N, H)), 42.0) * (1.0 - rough) * 0.45 * sh;

      vec3 roomTint = uHasBg == 1 ? mix(vec3(1.0), clamp(uEnvAvg * 1.55, 0.74, 1.30), 0.24) : vec3(1.0);
      vec3 col = alb * diff * 2.1 * roomTint + envCol * clearFres * ao * 0.55 + vec3(0.96, 0.88, 0.76) * spec;
      col = pow(acesTonemap(col), vec3(1.0 / 2.2));
      fragColor = vec4(col, 1.0);
      return;
    }

    // ------------------------------------------------------------------------
    // Material 5.0: Polished Steel / Brass Planetary Ball Bearings in Seam
    // ------------------------------------------------------------------------
    if (vMatId > 4.5) {
      float ndv = max(0.0, dot(N, V));
      vec3 f0 = vec3(0.80, 0.77, 0.70);
      vec3 fres = f0 + (1.0 - f0) * pow(1.0 - ndv, 5.0);
      vec3 R = reflect(-V, N);
      vec3 envCol = evalStudioEnv(R, 0.09);
      float ndl = max(0.0, dot(N, uKeyLight));
      float sh = 0.35 + 0.65 * sampleSelfShadow(vShadowCoord, ndl);
      vec3 H = normalize(uKeyLight + V);
      float glint = pow(max(0.0, dot(N, H)), 96.0) * 0.9 * sh;
      vec3 col = envCol * fres * (0.35 + 0.65 * ao) * sh + vec3(1.0, 0.97, 0.90) * glint;
      col = pow(acesTonemap(col), vec3(1.0 / 2.2));
      fragColor = vec4(col, 1.0);
      return;
    }

    // ------------------------------------------------------------------------
    // Material 3.0: Polished Dark Obsidian-Bronze Eye & Nose Cabochons
    // ------------------------------------------------------------------------
    if (vMatId > 2.5 && vMatId < 3.5) {
      float ndv = max(0.0, dot(N, V));
      float ndl = max(0.0, dot(N, uKeyLight));
      float sh = 0.35 + 0.65 * sampleSelfShadow(vShadowCoord, ndl);
      vec3 R = reflect(-V, N);
      vec3 envCol = evalStudioEnv(R, 0.06);
      float clearFres = 0.08 + 0.48 * pow(1.0 - ndv, 4.0);
      vec3 H = normalize(uKeyLight + V);
      float pinlight = pow(max(0.0, dot(N, H)), 140.0) * 1.45 * sh;
      vec3 baseObsidian = vec3(0.045, 0.032, 0.022) * (0.4 + 0.8 * ndl);
      vec3 col = baseObsidian + envCol * clearFres * 0.65 + vec3(1.0, 0.96, 0.86) * pinlight;
      col = pow(acesTonemap(col), vec3(1.0 / 2.2));
      fragColor = vec4(col, 1.0);
      return;
    }

    // ------------------------------------------------------------------------
    // Materials 0.0, 1.0, 2.0, 4.0: 24K Fire-Gilt Bronze Sculpture & Stand
    // ------------------------------------------------------------------------
    vec3 lp = vLocalPos;
    float microCast = vnoise3(lp * 42.0) * 0.65 + vnoise3(lp * 125.0) * 0.35;

    // Procedural normal micro-relief for chased brocade saddle, turned lathe stand deck & cloud terrace
    float brocadeWeight = clamp(1.0 - abs(vMatId - 1.0) * 1.8, 0.0, 1.0);
    // Smooth continuous parcel-gilt champagne accent strictly on fox tail tip & chest ruff (zero polygon seam!)
    float tailTipGlow = smoothstep(0.22, 0.25, lp.z) *
      (1.0 - smoothstep(0.035, 0.095, length(lp - vec3(0.015, 0.754, 0.242))));
    float chestBibGlow = (1.0 - smoothstep(0.035, 0.075, length((lp - vec3(0.106, 1.065, 0.062)) * vec3(1.2, 0.85, 1.2))));
    float electrumWeight = clamp(max(tailTipGlow, chestBibGlow), 0.0, 1.0) * (1.0 - brocadeWeight);

    float brocadeRelief = 0.5;
    float standGroovePatina = 1.0;
    if (brocadeWeight > 0.02) {
      const float epsB = 0.0022;
      float hC = evalSaddleBrocadeHeight(lp);
      brocadeRelief = hC;
      vec3 gradB = vec3(
        evalSaddleBrocadeHeight(lp + vec3(epsB, 0.0, 0.0)) - hC,
        evalSaddleBrocadeHeight(lp + vec3(0.0, epsB, 0.0)) - hC,
        evalSaddleBrocadeHeight(lp + vec3(0.0, 0.0, epsB)) - hC
      ) / epsB;
      vec3 worldGradB = rotateLocalToWorld(gradB);
      worldGradB -= N * dot(worldGradB, N);
      N = normalize(N - worldGradB * (0.011 * brocadeWeight));
    } else if (vMatId > 3.5 && vMatId < 4.5 && vLocalNorm.y > 0.55) {
      // Turned concentric lathe rings & lotus-petal radial engraving on upper gilt turntable deck
      float rCyl = length(lp.xz);
      float az = atan(lp.z, lp.x);
      float latheRing = sin(rCyl * 165.0);
      float lotusPetal = cos(az * 18.0) * smoothstep(0.66, 0.78, rCyl);
      vec2 radDir = normalize(lp.xz + vec2(1e-5));
      vec3 localTilt = vec3(radDir.x * latheRing * 0.065 - radDir.y * sin(az * 18.0) * 0.04, 0.0, radDir.y * latheRing * 0.065 + radDir.x * sin(az * 18.0) * 0.04);
      N = normalize(N + rotateLocalToWorld(localTilt));
      standGroovePatina = 0.76 + 0.24 * (0.5 + 0.5 * latheRing) * (0.7 + 0.3 * lotusPetal);
    } else if (lp.y < -0.042 && vLocalNorm.y > 0.55) {
      // Subtle chased auspicious cloud-scroll engraving on the oval bronze terrace top
      float c1 = sin(lp.x * 24.0 + cos(lp.z * 26.0) * 1.6);
      float c2 = cos(lp.z * 24.0 - sin(lp.x * 26.0) * 1.6);
      float cloudRel = smoothstep(-0.2, 0.5, c1 * c2);
      vec3 cloudTilt = vec3(cos(lp.x * 24.0) * 0.045, 0.0, -sin(lp.z * 24.0) * 0.045);
      N = normalize(N + rotateLocalToWorld(cloudTilt));
      standGroovePatina = 0.78 + 0.22 * cloudRel;
    } else {
      vec3 microN = vec3(
        vnoise3(lp * 95.0 + vec3(1.7, 0.0, 0.0)) - 0.5,
        vnoise3(lp * 95.0 + vec3(0.0, 2.3, 0.0)) - 0.5,
        vnoise3(lp * 95.0 + vec3(0.0, 0.0, 3.1)) - 0.5
      );
      N = normalize(N + rotateLocalToWorld(microN) * 0.022);
    }

    // Patina mask: crevices (low cavityAO or recessed brocade/lathe grooves) hold antique dark bronze patina!
    float patinaCrevice = smoothstep(0.16, 0.70, ao) * standGroovePatina;
    if (brocadeWeight > 0.02) {
      patinaCrevice *= mix(1.0, 0.46 + 0.54 * smoothstep(0.15, 0.72, brocadeRelief), brocadeWeight);
    }

    // Base Gold F0: authentic rich 24K imperial fire-gilt gold + subtle warm champagne-gold fox tip
    float horizDeck = smoothstep(0.82, 0.96, vWorldNorm.y) * (1.0 - smoothstep(-0.06, 0.02, lp.y));
    vec3 f0Gold = vec3(0.96, 0.70, 0.22);
    f0Gold = mix(f0Gold, vec3(0.95, 0.65, 0.17), horizDeck * 0.36);
    f0Gold = mix(f0Gold, vec3(0.89, 0.59, 0.19), brocadeWeight * (1.0 - smoothstep(0.2, 0.7, brocadeRelief)) * 0.65);
    f0Gold = mix(f0Gold, vec3(0.98, 0.85, 0.52), electrumWeight * 0.68);

    vec3 edgeDipTint = mix(vec3(0.05, 0.16, 0.24), vec3(0.02, 0.06, 0.10), electrumWeight);

    // Convex ridges are burnished smooth (rough ~ 0.145); horizontal terrace/stand decks slightly satin for rich 24K warmth
    float rough = mix(0.48, 0.145, patinaCrevice) + (microCast - 0.5) * 0.035 + horizDeck * 0.045;
    rough = clamp(rough, 0.10, 0.58);

    float ndv = max(0.001, dot(N, V));
    float ndl = max(0.0, dot(N, uKeyLight));
    float sh = sampleSelfShadow(vShadowCoord, ndl);

    vec3 fres = fresnelFireGilt(ndv, f0Gold, edgeDipTint);
    vec3 R = reflect(-V, N);

    // Sample stationary studio softbox environment (attenuate zenith glare ~14% on flat horizontal plinth decks)
    vec3 envSpec = evalStudioEnv(R, rough) * mix(1.0, 0.85, horizDeck);
    // Warm multiple-scattering golden self-bounce inside concave golden folds (prevents black metal holes!)
    vec3 goldSelfBounce = f0Gold * f0Gold * vec3(0.56, 0.42, 0.16) * (1.0 - ao) * 1.45;

    // Direct studio key softbox GGX-style dual specular lobe (tight burnished glint + broad warm gold sheen)
    vec3 H = normalize(uKeyLight + V);
    float ndh = max(0.0, dot(N, H));
    float specExpTight = mix(24.0, 118.0, 1.0 - rough);
    float specTight = pow(ndh, specExpTight) * mix(0.25, 1.35, 1.0 - rough) * sh;
    float specBroad = pow(ndh, 12.0) * 0.34 * (0.35 + 0.65 * sh);

    vec3 metalCol = (envSpec * (0.38 + 0.62 * ao) * (0.58 + 0.42 * sh) + goldSelfBounce) * fres;
    // Champagne-ivory gold softbox specular highlight + warm mid-gold broad sheen
    vec3 glintTint = mix(vec3(1.0, 0.94, 0.78), vec3(1.0, 0.97, 0.90), electrumWeight * 0.6);
    metalCol += glintTint * specTight * fres + f0Gold * specBroad * ndl;

    // Antique dark umber bronze patina nestled in deep carved crevices (vec3(0.18, 0.11, 0.05))
    vec3 patinaRoomTint = uHasBg == 1 ? mix(vec3(1.0), clamp(uEnvAvg * 1.55, 0.74, 1.30), 0.24) : vec3(1.0);
    vec3 antiquePatina = vec3(0.175, 0.108, 0.048) * patinaRoomTint * (0.32 + 0.75 * ndl * sh + 0.25 * clamp(N.y * 0.5 + 0.5, 0.0, 1.0));
    vec3 col = mix(antiquePatina, metalCol, mix(0.26, 1.0, patinaCrevice));

    col = pow(acesTonemap(col), vec3(1.0 / 2.2));
    fragColor = vec4(col, 1.0);
  }`;

  // --- Initialize WebGL 2 Context (or Graceful Canvas 2D Fallback) ---
  let gl = null;
  let glReady = false;
  let shadowProg = null, deskProg = null, meshProg = null;
  let shadowLocs = null, deskLocs = null, meshLocs = null;
  let shadowFbo = null, shadowDepthTex = null, emptyVao = null;
  let rotatingGpu = null, bearingsGpu = null, walnutGpu = null;
  let ctx2d = null;

  function compileShader(context, type, src) {
    const sh = context.createShader(type);
    context.shaderSource(sh, src);
    context.compileShader(sh);
    if (!context.getShaderParameter(sh, context.COMPILE_STATUS)) {
      context.deleteShader(sh);
      return null;
    }
    return sh;
  }

  function linkProgram(context, vsSrc, fsSrc) {
    const vs = compileShader(context, context.VERTEX_SHADER, vsSrc);
    const fs = compileShader(context, context.FRAGMENT_SHADER, fsSrc);
    if (!vs || !fs) return null;
    const prog = context.createProgram();
    context.attachShader(prog, vs);
    context.attachShader(prog, fs);
    context.linkProgram(prog);
    context.deleteShader(vs);
    context.deleteShader(fs);
    if (!context.getProgramParameter(prog, context.LINK_STATUS)) {
      context.deleteProgram(prog);
      return null;
    }
    return prog;
  }

  function uploadMeshVao(context, mesh) {
    const vao = context.createVertexArray();
    context.bindVertexArray(vao);

    const vbo = context.createBuffer();
    context.bindBuffer(context.ARRAY_BUFFER, vbo);
    context.bufferData(context.ARRAY_BUFFER, mesh.vertices, context.STATIC_DRAW);

    const ibo = context.createBuffer();
    context.bindBuffer(context.ELEMENT_ARRAY_BUFFER, ibo);
    context.bufferData(context.ELEMENT_ARRAY_BUFFER, mesh.indices, context.STATIC_DRAW);

    const STRIDE = 32; // 8 * 4 bytes
    context.enableVertexAttribArray(0);
    context.vertexAttribPointer(0, 3, context.FLOAT, false, STRIDE, 0);
    context.enableVertexAttribArray(1);
    context.vertexAttribPointer(1, 3, context.FLOAT, false, STRIDE, 12);
    context.enableVertexAttribArray(2);
    context.vertexAttribPointer(2, 2, context.FLOAT, false, STRIDE, 24);

    context.bindVertexArray(null);
    return { vao, vbo, ibo, indexCount: mesh.indices.length };
  }

  function initWebGL() {
    try {
      gl = stage.getContext('webgl2', {
        alpha: false,
        antialias: true,
        depth: true,
        powerPreference: 'high-performance',
        preserveDrawingBuffer: false
      });
    } catch {
      gl = null;
    }
    if (!gl) return false;

    shadowProg = linkProgram(gl, SHADOW_VERT, SHADOW_FRAG);
    deskProg = linkProgram(gl, DESK_VERT, DESK_FRAG);
    meshProg = linkProgram(gl, MESH_VERT, MESH_FRAG);
    if (!shadowProg || !deskProg || !meshProg) {
      gl = null;
      return false;
    }

    shadowLocs = {
      uLightVP: gl.getUniformLocation(shadowProg, 'uLightVP'),
      uRotCS: gl.getUniformLocation(shadowProg, 'uRotCS')
    };
    deskLocs = {
      uRes: gl.getUniformLocation(deskProg, 'uRes'),
      uCamPos: gl.getUniformLocation(deskProg, 'uCamPos'),
      uCamRight: gl.getUniformLocation(deskProg, 'uCamRight'),
      uCamUp: gl.getUniformLocation(deskProg, 'uCamUp'),
      uCamFwd: gl.getUniformLocation(deskProg, 'uCamFwd'),
      uTanHalfFov: gl.getUniformLocation(deskProg, 'uTanHalfFov'),
      uLightVP: gl.getUniformLocation(deskProg, 'uLightVP'),
      uShadowTex: gl.getUniformLocation(deskProg, 'uShadowTex'),
      uHasBg: gl.getUniformLocation(deskProg, 'uHasBg'),
      uBgSharp: gl.getUniformLocation(deskProg, 'uBgSharp'),
      uBgBlur: gl.getUniformLocation(deskProg, 'uBgBlur'),
      uBgBlurAmt: gl.getUniformLocation(deskProg, 'uBgBlurAmt'),
      uBgUv: gl.getUniformLocation(deskProg, 'uBgUv'),
      uObjTrans: gl.getUniformLocation(deskProg, 'uObjTrans')
    };
    meshLocs = {
      uViewProj: gl.getUniformLocation(meshProg, 'uViewProj'),
      uLightVP: gl.getUniformLocation(meshProg, 'uLightVP'),
      uRotCS: gl.getUniformLocation(meshProg, 'uRotCS'),
      uObjTrans: gl.getUniformLocation(meshProg, 'uObjTrans'),
      uCamPos: gl.getUniformLocation(meshProg, 'uCamPos'),
      uCamRight: gl.getUniformLocation(meshProg, 'uCamRight'),
      uCamUp: gl.getUniformLocation(meshProg, 'uCamUp'),
      uKeyLight: gl.getUniformLocation(meshProg, 'uKeyLight'),
      uShadowTex: gl.getUniformLocation(meshProg, 'uShadowTex'),
      uHasBg: gl.getUniformLocation(meshProg, 'uHasBg'),
      uBgSharp: gl.getUniformLocation(meshProg, 'uBgSharp'),
      uBgBlur: gl.getUniformLocation(meshProg, 'uBgBlur'),
      uBgBlurAmt: gl.getUniformLocation(meshProg, 'uBgBlurAmt'),
      uBgUv: gl.getUniformLocation(meshProg, 'uBgUv'),
      uEnvAvg: gl.getUniformLocation(meshProg, 'uEnvAvg'),
      uEnvTop: gl.getUniformLocation(meshProg, 'uEnvTop'),
      uEnvBot: gl.getUniformLocation(meshProg, 'uEnvBot')
    };

    // Depth-only 512x512 Shadow Map FBO (NEAREST filtering works universally across 100% of WebGL 2 GPUs)
    shadowDepthTex = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, shadowDepthTex);
    gl.texImage2D(
      gl.TEXTURE_2D, 0, gl.DEPTH_COMPONENT24,
      SHADOW_RES, SHADOW_RES, 0,
      gl.DEPTH_COMPONENT, gl.UNSIGNED_INT, null
    );
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);

    shadowFbo = gl.createFramebuffer();
    gl.bindFramebuffer(gl.FRAMEBUFFER, shadowFbo);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.TEXTURE_2D, shadowDepthTex, 0);
    gl.drawBuffers([gl.NONE]);
    gl.readBuffer(gl.NONE);
    const fboOk = gl.checkFramebufferStatus(gl.FRAMEBUFFER) === gl.FRAMEBUFFER_COMPLETE;
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    if (!fboOk) {
      gl = null;
      return false;
    }

    emptyVao = gl.createVertexArray();
    rotatingGpu = uploadMeshVao(gl, rotatingCombinedMesh);
    bearingsGpu = uploadMeshVao(gl, bearingsMesh);
    walnutGpu = uploadMeshVao(gl, walnutBaseMesh);

    gl.enable(gl.CULL_FACE);
    gl.cullFace(gl.BACK);
    return true;
  }

  glReady = initWebGL();
  if (!glReady) {
    ctx2d = stage.getContext('2d');
  }

  stage.addEventListener('webglcontextlost', event => {
    event.preventDefault();
    glReady = false;
  });
  stage.addEventListener('webglcontextrestored', () => {
    glReady = initWebGL();
    renderScene();
  });

  function resizeStage() {
    viewWidth = Math.max(1, window.innerWidth || document.documentElement.clientWidth || 1280);
    viewHeight = Math.max(1, window.innerHeight || document.documentElement.clientHeight || 800);
    pixelRatio = __isSwGL() ? Math.min(1, 960 / Math.max(1, viewWidth, viewHeight)) : Math.min(2, Math.max(1, window.devicePixelRatio || 1));
    const targetW = Math.min(4096, Math.round(viewWidth * pixelRatio));
    const targetH = Math.min(4096, Math.round(viewHeight * pixelRatio));
    if (stage.width !== targetW || stage.height !== targetH) {
      stage.width = targetW;
      stage.height = targetH;
    }
    updateCamera();
    renderScene();
  }

  // Graceful Contiguous-Mesh Canvas 2D Painter's-Algorithm Fallback (lazily baked only if WebGL 2 is unavailable)
  let fallback2DCache = null;
  function ensureFallback2DMeshes() {
    if (fallback2DCache) return fallback2DCache;
    const coarseSculpt = bakeSculptureMesh(0.042);
    const coarseStand = buildTurntableMesh(56);
    fallback2DCache = {
      rotating: mergeMeshes(coarseSculpt, coarseStand),
      walnut: buildWalnutBaseMesh(48)
    };
    return fallback2DCache;
  }

  function renderCanvas2DFallback() {
    if (!ctx2d) return;
    const cache = ensureFallback2DMeshes();
    const w = stage.width, h = stage.height;
    ctx2d.save();
    ctx2d.scale(w / viewWidth, h / viewHeight);

    const hasRealBg = Boolean(backdrop && backdrop.draw2DBackground(ctx2d, viewWidth, viewHeight, false));
    if (!hasRealBg) {
      const grad = ctx2d.createRadialGradient(
        viewWidth * 0.5, viewHeight * 0.5, 40,
        viewWidth * 0.5, viewHeight * 0.5, Math.max(viewWidth, viewHeight) * 0.72
      );
      grad.addColorStop(0, '#c8c0b4');
      grad.addColorStop(1, '#827b71');
      ctx2d.fillStyle = grad;
      ctx2d.fillRect(0, 0, viewWidth, viewHeight);
    } else {
      const pose = backdrop.getPose();
      ctx2d.translate(viewWidth * (0.5 + pose.objX), viewHeight * (0.5 + pose.objY));
      ctx2d.scale(pose.objScale, pose.objScale);
      ctx2d.translate(-viewWidth * 0.5, -viewHeight * 0.5);
    }

    const theta = sim.state.angle;
    const ct = Math.cos(theta), st = Math.sin(theta);
    const faces = [];

    const collectContiguous = (mesh, cs, sn) => {
      const V = mesh.vertices;
      const I = mesh.indices;
      for (let t = 0; t < I.length; t += 3) {
        const i0 = I[t] * 8, i1 = I[t + 1] * 8, i2 = I[t + 2] * 8;
        const p0x = V[i0] * cs - V[i0 + 2] * sn, p0y = V[i0 + 1], p0z = V[i0] * sn + V[i0 + 2] * cs;
        const p1x = V[i1] * cs - V[i1 + 2] * sn, p1y = V[i1 + 1], p1z = V[i1] * sn + V[i1 + 2] * cs;
        const p2x = V[i2] * cs - V[i2 + 2] * sn, p2y = V[i2 + 1], p2z = V[i2] * sn + V[i2 + 2] * cs;
        const [s0x, s0y] = worldToScreen(p0x, p0y, p0z);
        const [s1x, s1y] = worldToScreen(p1x, p1y, p1z);
        const [s2x, s2y] = worldToScreen(p2x, p2y, p2z);
        // Backface cull in 2D screen space (CCW winding in Y-down screen has cross < 0)
        if ((s1x - s0x) * (s2y - s0y) - (s1y - s0y) * (s2x - s0x) >= 0) continue;
        const nx = V[i0 + 3] * cs - V[i0 + 5] * sn;
        const ny = V[i0 + 4];
        const nz = V[i0 + 3] * sn + V[i0 + 5] * cs;
        const wz = (p0z + p1z + p2z) / 3;
        const light = Math.max(0.10, nx * KEY_LIGHT_DIR[0] + ny * KEY_LIGHT_DIR[1] + nz * KEY_LIGHT_DIR[2]);
        faces.push({ z: wz, s0x, s0y, s1x, s1y, s2x, s2y, light, ao: V[i0 + 6], mat: V[i0 + 7] });
      }
    };

    collectContiguous(cache.walnut, 1, 0);
    // Insert 24 planetary ball-bearing glints rolling at 0.5 * theta inside the bearing seam
    for (let b = 0; b < 24; b++) {
      const az = (b / 24) * Math.PI * 2 + theta * 0.5;
      const bx = 0.752 * Math.cos(az);
      const bz = 0.752 * Math.sin(az);
      if (bz > -0.15) {
        const [sx, sy, sc] = worldToScreen(bx, -0.381, bz);
        faces.push({ z: bz, ball: true, sx, sy, rad: Math.max(1.8, 0.019 * sc) });
      }
    }
    collectContiguous(cache.rotating, ct, st);
    faces.sort((a, b) => a.z - b.z);

    ctx2d.lineJoin = 'round';
    ctx2d.lineWidth = 0.55;
    for (let i = 0; i < faces.length; i++) {
      const f = faces[i];
      if (f.ball) {
        ctx2d.fillStyle = '#efe5cf';
        ctx2d.beginPath();
        ctx2d.arc(f.sx, f.sy, f.rad, 0, Math.PI * 2);
        ctx2d.fill();
        continue;
      }
      const l = f.light * (0.45 + 0.55 * f.ao);
      let color;
      if (f.mat > 6.5) {
        color = `rgb(${Math.round(22 + 24 * l)},${Math.round(15 + 16 * l)},${Math.round(9 + 10 * l)})`;
      } else if (f.mat > 5.5) {
        color = `rgb(${Math.round(44 + 66 * l)},${Math.round(27 + 42 * l)},${Math.round(17 + 26 * l)})`;
      } else if (f.mat > 2.5 && f.mat < 3.5) {
        color = '#241a12';
      } else {
        const spec = Math.pow(Math.max(0, f.light), 7) * 52;
        color = `rgb(${Math.min(255, Math.round(96 + 148 * l + spec))},${Math.min(255, Math.round(66 + 112 * l + spec * 0.9))},${Math.min(255, Math.round(18 + 44 * l + spec * 0.65))})`;
      }
      ctx2d.fillStyle = color;
      ctx2d.strokeStyle = color;
      ctx2d.beginPath();
      ctx2d.moveTo(f.s0x, f.s0y);
      ctx2d.lineTo(f.s1x, f.s1y);
      ctx2d.lineTo(f.s2x, f.s2y);
      ctx2d.closePath();
      ctx2d.fill();
      ctx2d.stroke();
    }
    ctx2d.restore();
  }

  function renderScene() {
    if (!glReady || !gl) {
      renderCanvas2DFallback();
      return;
    }

    const theta = sim.state.angle;
    const cs = Math.cos(theta), sn = Math.sin(theta);
    const csHalf = Math.cos(theta * 0.5), snHalf = Math.sin(theta * 0.5);

    // --- Pass 1: 512x512 Directional Shadow Map ---
    gl.bindFramebuffer(gl.FRAMEBUFFER, shadowFbo);
    gl.viewport(0, 0, SHADOW_RES, SHADOW_RES);
    gl.enable(gl.DEPTH_TEST);
    gl.depthMask(true);
    gl.clear(gl.DEPTH_BUFFER_BIT);

    gl.useProgram(shadowProg);
    gl.uniformMatrix4fv(shadowLocs.uLightVP, false, lightVP);

    gl.uniform2f(shadowLocs.uRotCS, cs, sn);
    gl.bindVertexArray(rotatingGpu.vao);
    gl.drawElements(gl.TRIANGLES, rotatingGpu.indexCount, gl.UNSIGNED_INT, 0);

    gl.uniform2f(shadowLocs.uRotCS, 1.0, 0.0);
    gl.bindVertexArray(walnutGpu.vao);
    gl.drawElements(gl.TRIANGLES, walnutGpu.indexCount, gl.UNSIGNED_INT, 0);

    // --- Pass 2: Main Studio Beauty Pass ---
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, stage.width, stage.height);
    gl.clear(gl.DEPTH_BUFFER_BIT);

    let bu = null;
    if (backdrop) {
      backdrop.bindWebGLTextures(gl, 0, 1);
      bu = backdrop.getWebGLUniforms(viewWidth, viewHeight);
    }
    gl.activeTexture(gl.TEXTURE2);
    gl.bindTexture(gl.TEXTURE_2D, shadowDepthTex);

    // 2a. Seamless Studio Backdrop & Desk Plane with Live Rotating Cast Silhouette Shadow
    gl.disable(gl.DEPTH_TEST);
    gl.depthMask(false);
    gl.useProgram(deskProg);
    gl.uniform2f(deskLocs.uRes, stage.width, stage.height);
    gl.uniform3fv(deskLocs.uCamPos, camState.pos);
    gl.uniform3fv(deskLocs.uCamRight, camState.right);
    gl.uniform3fv(deskLocs.uCamUp, camState.up);
    gl.uniform3fv(deskLocs.uCamFwd, camState.fwd);
    gl.uniform1f(deskLocs.uTanHalfFov, camState.tanHalfFov);
    gl.uniformMatrix4fv(deskLocs.uLightVP, false, lightVP);
    gl.uniform1i(deskLocs.uShadowTex, 2);
    if (bu) {
      gl.uniform1i(deskLocs.uHasBg, bu.active);
      gl.uniform1i(deskLocs.uBgSharp, 0);
      gl.uniform1i(deskLocs.uBgBlur, 1);
      gl.uniform1f(deskLocs.uBgBlurAmt, bu.blur);
      gl.uniform4fv(deskLocs.uBgUv, bu.uvTrans);
      gl.uniform4fv(deskLocs.uObjTrans, bu.objTrans);
    } else {
      gl.uniform1i(deskLocs.uHasBg, 0);
      gl.uniform4f(deskLocs.uObjTrans, 0, 0, 1, 0);
    }
    gl.bindVertexArray(emptyVao);
    gl.drawArrays(gl.TRIANGLES, 0, 3);

    // 2b. 3D Meshes (Fixed Walnut Base -> Planetary 0.5x Bearings -> Rotating 1.0x Gilt Stand & Sculpture)
    gl.enable(gl.DEPTH_TEST);
    gl.depthMask(true);
    gl.useProgram(meshProg);
    gl.uniformMatrix4fv(meshLocs.uViewProj, false, camState.viewProj);
    gl.uniformMatrix4fv(meshLocs.uLightVP, false, lightVP);
    gl.uniform3fv(meshLocs.uCamPos, camState.pos);
    gl.uniform3fv(meshLocs.uCamRight, camState.right);
    gl.uniform3fv(meshLocs.uCamUp, camState.up);
    gl.uniform3fv(meshLocs.uKeyLight, KEY_LIGHT_DIR);
    gl.uniform1i(meshLocs.uShadowTex, 2);
    if (bu) {
      gl.uniform1i(meshLocs.uHasBg, bu.active);
      gl.uniform1i(meshLocs.uBgSharp, 0);
      gl.uniform1i(meshLocs.uBgBlur, 1);
      gl.uniform1f(meshLocs.uBgBlurAmt, bu.blur);
      gl.uniform4fv(meshLocs.uBgUv, bu.uvTrans);
      gl.uniform4fv(meshLocs.uObjTrans, bu.objTrans);
      gl.uniform3fv(meshLocs.uEnvAvg, bu.envAvg);
      gl.uniform3fv(meshLocs.uEnvTop, bu.envTop);
      gl.uniform3fv(meshLocs.uEnvBot, bu.envBot);
    } else {
      gl.uniform1i(meshLocs.uHasBg, 0);
      gl.uniform4f(meshLocs.uObjTrans, 0, 0, 1, 0);
    }

    // Stationary lower octagonal black walnut base
    gl.uniform2f(meshLocs.uRotCS, 1.0, 0.0);
    gl.bindVertexArray(walnutGpu.vao);
    gl.drawElements(gl.TRIANGLES, walnutGpu.indexCount, gl.UNSIGNED_INT, 0);

    // Planetary ball bearings rolling at exact half angular velocity (0.5 * theta)
    gl.uniform2f(meshLocs.uRotCS, csHalf, snHalf);
    gl.bindVertexArray(bearingsGpu.vao);
    gl.drawElements(gl.TRIANGLES, bearingsGpu.indexCount, gl.UNSIGNED_INT, 0);

    // Upper carved gilt turntable stand + cloud terrace + 24K gilt Tang Steed & Perched Little Fox
    gl.uniform2f(meshLocs.uRotCS, cs, sn);
    gl.bindVertexArray(rotatingGpu.vao);
    gl.drawElements(gl.TRIANGLES, rotatingGpu.indexCount, gl.UNSIGNED_INT, 0);

    gl.bindVertexArray(null);
  }

  // --- Animation Loop (Auto-Sleeps at Rest for Zero Idle CPU / Battery Drain) ---
  let rafId = 0;
  let lastFrameMs = 0;

  function tick(nowMs) {
    rafId = 0;
    const rawDt = lastFrameMs > 0 ? (nowMs - lastFrameMs) / 1000 : 1 / 60;
    lastFrameMs = nowMs;
    const dt = Number.isFinite(rawDt) && rawDt > 0 ? Math.min(rawDt, 0.10) : 1 / 60;

    sim.step(dt);
    updateBearingAudio(sim.state.omega, dt);
    renderScene();

    if (sim.isActive() && document.visibilityState !== 'hidden') {
      rafId = __scheduleNextTick(tick);
    } else {
      lastFrameMs = 0;
      updateBearingAudio(0, 0);
      scheduleAudioIdleSuspend();
    }
  }

  function requestFrame() {
    if (rafId || document.visibilityState === 'hidden') return;
    lastFrameMs = 0;
    rafId = requestAnimationFrame(tick);
  }

  // --- Hardware & Lifecycle Hygiene (visibilitychange + pagehide, R194) ---
  document.addEventListener('visibilitychange', () => {
    if (document.visibilityState === 'hidden') {
      if (rafId) {
        cancelAnimationFrame(rafId);
        rafId = 0;
      }
      lastFrameMs = 0;
      silenceAndSuspendAudio(true);
    } else {
      renderScene();
      if (sim.isActive()) requestFrame();
    }
  });

  window.addEventListener('pagehide', () => {
    if (rafId) {
      cancelAnimationFrame(rafId);
      rafId = 0;
    }
    clearTimeout(audioSuspendTimer);
    if (audioCtx) {
      try { audioCtx.close(); } catch {}
      audioCtx = null;
      audioNodes = null;
    }
  });

  window.addEventListener('resize', resizeStage);

  translate();
  resizeStage();
  scheduleChromeHide(3200);
  if (sim.isActive()) requestFrame();
})();
