// Deterministic 3D Sculpture Iso-Mesh, Anatomical Invariants & Flywheel Bearing State Test.
import assert from 'node:assert/strict';
import '../app.js';

const core = globalThis.__giltSteedCore;
assert.ok(core, 'Expected __giltSteedCore from app.js');

// 1. Bake 3D Smooth Sculpture Iso-Mesh & Lathe Mechanical Stand Meshes
const t0 = performance.now();
const sculpt = core.bakeSculptureMesh(0.0155);
const turntable = core.buildTurntableMesh(144);
const bearings = core.buildBearingsMesh(24);
const walnut = core.buildWalnutBaseMesh(160);
const bakeMs = performance.now() - t0;

assert.ok(sculpt.vertexCount > 18000, `Expected high-res sculpture vertexCount > 18000, got ${sculpt.vertexCount}`);
assert.ok(sculpt.triangleCount > 36000, `Expected high-res sculpture triangleCount > 36000, got ${sculpt.triangleCount}`);
assert.ok(turntable.triangleCount > 2500, 'Expected detailed 36-flute turntable mesh');
assert.ok(bearings.triangleCount > 3000, 'Expected 24 planetary ball bearings mesh');
assert.ok(walnut.triangleCount > 2000, 'Expected octagonal walnut plinth mesh');

// 2. Verify all vertices & normals are finite unit vectors (no NaN / Infinity) & check anatomical landmarks
let minX = Infinity, maxX = -Infinity;
let minY = Infinity, maxY = -Infinity;
let minZ = Infinity, maxZ = -Infinity;

let foxEarVerts = 0;
let horseEarVerts = 0;
let horseMuzzleVerts = 0;
let foxSnoutVerts = 0;
let foxTailBrushVerts = 0;
let legFL = 0, legFRRaised = 0, legHL = 0, legHR = 0;
const matCounts = [0, 0, 0, 0];

const V = sculpt.vertices;
for (let i = 0; i < sculpt.vertexCount; i++) {
  const o = i * 8;
  const px = V[o], py = V[o + 1], pz = V[o + 2];
  const nx = V[o + 3], ny = V[o + 4], nz = V[o + 5];
  const ao = V[o + 6], mat = V[o + 7];

  assert.ok(
    Number.isFinite(px) && Number.isFinite(py) && Number.isFinite(pz) &&
    Number.isFinite(nx) && Number.isFinite(ny) && Number.isFinite(nz) &&
    Number.isFinite(ao) && Number.isFinite(mat),
    `Non-finite vertex attribute at vertex ${i}`
  );

  const nLen = Math.hypot(nx, ny, nz);
  assert.ok(Math.abs(nLen - 1.0) < 1e-3, `Non-unit normal |N|=${nLen} at vertex ${i}`);
  assert.ok(ao >= 0 && ao <= 1.0001, `Out-of-range cavityAO=${ao}`);

  // Check SDF Newton projection accuracy on a strided sample
  if ((i & 31) === 0) {
    const sdfErr = Math.abs(core.evalSculptureSdf(px, py, pz));
    assert.ok(sdfErr < 0.012, `Vertex ${i} drifted from iso-surface: |sdf|=${sdfErr}`);
  }

  if (px < minX) minX = px; if (px > maxX) maxX = px;
  if (py < minY) minY = py; if (py > maxY) maxY = py;
  if (pz < minZ) minZ = pz; if (pz > maxZ) maxZ = pz;

  const mIdx = Math.round(mat);
  if (mIdx >= 0 && mIdx < 4) matCounts[mIdx]++;

  // Landmark detectors
  if (py > 1.38 && px > -0.06 && px < 0.22) foxEarVerts++;
  if (py > 1.36 && px > 0.52 && px < 0.72) horseEarVerts++;
  if (px > 0.78 && py > 0.94 && py < 1.12) horseMuzzleVerts++;
  if (px > 0.17 && px < 0.26 && py > 1.19 && py < 1.26 && pz > 0.08) foxSnoutVerts++;
  if (pz > 0.26 && py > 0.72 && py < 0.96 && px > -0.28 && px < 0.08) foxTailBrushVerts++;

  // Four distinct legs at y in [0.14, 0.26]
  if (py > 0.14 && py < 0.26) {
    if (px > 0.30 && px < 0.48 && pz < -0.08) legFL++;
    if (px > 0.44 && px < 0.65 && pz > 0.08) legFRRaised++;
    if (px < -0.30 && px > -0.48 && pz < -0.08) legHL++;
    if (px < -0.45 && px > -0.62 && pz > 0.08) legHR++;
  }
}

assert.ok(minY < -0.15 && maxY > 1.40, `Expected full height [-0.18..1.45], got [${minY.toFixed(3)}, ${maxY.toFixed(3)}]`);
assert.ok(minX < -0.78 && maxX > 0.82, `Expected full horse tail-to-muzzle length, got [${minX.toFixed(3)}, ${maxX.toFixed(3)}]`);
assert.ok(foxEarVerts > 60, `Expected crisp perched fox triangular ears, got ${foxEarVerts} verts`);
assert.ok(horseEarVerts > 40, `Expected crisp pricked horse ears, got ${horseEarVerts} verts`);
assert.ok(horseMuzzleVerts > 50, `Expected distinct horse muzzle, got ${horseMuzzleVerts} verts`);
assert.ok(foxSnoutVerts > 15, `Expected distinct pointed fox snout, got ${foxSnoutVerts} verts`);
assert.ok(foxTailBrushVerts > 120, `Expected plump curled fox tail on +Z saddle flank, got ${foxTailBrushVerts} verts`);
assert.ok(legFL > 30 && legFRRaised > 30 && legHL > 30 && legHR > 30,
  `Expected all 4 distinct horse legs, got FL=${legFL}, FR=${legFRRaised}, HL=${legHL}, HR=${legHR}`);
assert.ok(matCounts[0] > 1000 && matCounts[1] > 300 && matCounts[2] > 10 && matCounts[3] > 20,
  `Expected all 4 sculpture material zones populated: ${matCounts.join(', ')}`);

// 3. Verify Turntable Flywheel Monotonic Deceleration & Convergence to Exact Rest
for (const initW of [14.5, -9.2, 0.85, -0.85]) {
  const sim = core.createTurntableSim(0, initW);
  let prevAbsW = Math.abs(sim.state.omega);
  let steps = 0;
  while (sim.isActive() && steps < 1500) {
    sim.step(1 / 60);
    const curAbsW = Math.abs(sim.state.omega);
    assert.ok(Number.isFinite(sim.state.angle) && Number.isFinite(sim.state.omega), 'Non-finite sim state');
    assert.ok(curAbsW <= prevAbsW + 1e-12, `Omega failed monotonic decay: ${curAbsW} > ${prevAbsW}`);
    assert.ok(sim.state.omega * initW >= 0, 'Omega overshot sign during bearing friction decay');
    prevAbsW = curAbsW;
    steps++;
  }
  assert.equal(sim.state.omega, 0, `Expected flywheel to converge to exact rest (initW=${initW})`);
  assert.ok(!sim.isActive(), 'Expected sim.isActive() === false at rest');
}

// Verify opening glide lands accurately on HERO_ANGLE
{
  const disp = core.computeGlideDisplacement(-0.85);
  const sim = core.createTurntableSim(core.HERO_ANGLE - disp, -0.85);
  for (let i = 0; i < 600 && sim.isActive(); i++) sim.step(1 / 60);
  assert.ok(Math.abs(sim.state.angle - core.HERO_ANGLE) < 1e-4, 'Opening glide must settle at HERO_ANGLE');
}

// 4. 40-Round Seeded Random Vigorous Flicks, Slow Drags, Grab-Stops, Rest-Align & Background dt Spikes
{
  let seed = 0x9e3779b9;
  const rand = () => {
    seed ^= seed << 13;
    seed ^= seed >>> 17;
    seed ^= seed << 5;
    return (seed >>> 0) / 4294967296;
  };

  const sim = core.createTurntableSim(core.HERO_ANGLE, 0);
  for (let round = 0; round < 40; round++) {
    const action = rand();
    if (action < 0.45) {
      // Vigorous positive or negative flick
      sim.flick((rand() - 0.5) * 32.0);
      for (let f = 0; f < 25; f++) sim.step(0.016);
    } else if (action < 0.72) {
      // Grab-stop and slow 360-deg inspection drag
      sim.state.dragging = true;
      sim.state.omega = 0;
      for (let f = 0; f < 12; f++) {
        sim.state.angle += (rand() - 0.5) * 0.22;
        sim.step(0.016);
      }
      sim.state.dragging = false;
      sim.state.omega = (rand() - 0.5) * 2.5;
      sim.step(0.016);
    } else if (action < 0.88) {
      // Rest & align spring back to HERO_ANGLE
      sim.restAndAlign(false);
      for (let f = 0; f < 90; f++) sim.step(1 / 60);
      assert.ok(Math.abs(((sim.state.angle - core.HERO_ANGLE + Math.PI) % (Math.PI * 2) + Math.PI * 2) % (Math.PI * 2) - Math.PI) < 0.02);
    } else {
      // Huge background tab return dt spike (e.g. 48 seconds)
      sim.step(48.0);
      sim.step(NaN);
      sim.step(-1.0);
    }
    assert.ok(Number.isFinite(sim.state.angle) && Number.isFinite(sim.state.omega), `NaN/Infinity at round ${round}`);
    assert.ok(Math.abs(sim.state.omega) <= sim.MAX_OMEGA + 1e-9, `Omega exceeded MAX_OMEGA at round ${round}`);
  }
}

console.log(
  `PASS state-test gilt-steed: baked ${sculpt.vertexCount} verts / ${sculpt.triangleCount} tris in ${bakeMs.toFixed(1)}ms, ` +
  `4 legs + fox ears/snout/curled-tail verified, monotonic bearing decay & 40-round fuzz clean`
);
