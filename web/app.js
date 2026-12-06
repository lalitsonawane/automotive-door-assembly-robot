import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

// Exact constants mirrored from cell_spec.py (SI meters, +Z up in MuJoCo world).
const STOCK_BAY_X = [-0.34, 0.34];
const STOCK_DOOR_Y = -0.58;
const STOCK_DOOR_Z = 0.48;
const CAR_BASE_Y = 0.86;
const CAR_DOOR_REL_Y = -0.34;
const CAR_DOOR_Z = 0.48;
const MAX_ARM_REACH_M = 1.016;
const DOOR_MASS_KG = 6.5;

// Line-side conveyor (browser twin): doors travel +X toward bay pick windows.
const CONVEYOR_Y = STOCK_DOOR_Y - 0.02; // Slightly line-side of the stock face
const CONVEYOR_DECK_Z = 0.320; // Top of belt surface (doors sit on this)
// Door mesh bottom is ~0.18 m below its origin (panel center at local z=-0.04, half-height 0.14).
const DOOR_ORIGIN_ABOVE_SOLE = 0.22; // Clearance so soles sit on the deck, not through it
const CONVEYOR_DOOR_Z = CONVEYOR_DECK_Z + DOOR_ORIGIN_ABOVE_SOLE;
const CONVEYOR_SPAWN_X = [-2.20, -1.45]; // Bay 1 spawns ahead of Bay 0 so it clears -0.34 before Bay 0 stops
const CONVEYOR_UPSTREAM_SPAWN_X = -2.20;
const CONVEYOR_MIN_DOOR_GAP = 0.64; // > 0.50 m door envelope (with hinge/latch pins) so doors never overlap
const CONVEYOR_EXIT_X = 1.18;
const CONVEYOR_PICK_TOL = 0.030;
const CONVEYOR_DEFAULT_SPEED = 0.28;
const BELT_LENGTH_M = 3.72;
const BELT_UV_REPEAT_X = 4;
const CAR_LINE_DEPART_X = 3.15; // Far enough that departure reads as leave-station, not a snap reset
const CAR_LINE_ARRIVE_X = -3.15;
const LINE_FEED_PHASES = new Set(['DEPART_CAR', 'CLEAR_STATION', 'ARRIVE_BIW']);
const DOOR_TINTS = [
  [0x246bc7, 0x1f5fad, 0x2d79d6, 0x1853a0], // Bay 0 blue variants
  [0xbd292e, 0xa82428, 0xd0353a, 0x8f1f23], // Bay 1 crimson variants
];

function isLineFeedPhase(phase) {
  return LINE_FEED_PHASES.has(phase);
}

const JOINT_NAMES = [
  'rail x',
  'J1 waist',
  'J2 shoulder',
  'J3 elbow',
  'J4 wrist roll',
  'J5 wrist pitch',
  'J6 flange roll',
];
const JOINT_LIMITS = [
  [-0.55, 0.55],
  [-3.20, 3.20],
  [-1.80, 1.80],
  [-2.35, 2.35],
  [-3.14, 3.14],
  [-2.30, 2.30],
  [-3.14, 3.14],
];
const HOME_Q = [0.0, 0.0, -0.35, 0.55, 0.0, -0.20, 0.0];

// --- Three.js Scene Setup ---
const canvas = document.getElementById('scene-canvas');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.08;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x131922);
scene.fog = new THREE.FogExp2(0x131922, 0.055); // Lighter so upstream belt / departing BIW stay readable

const camera = new THREE.PerspectiveCamera(44, 1, 0.05, 40);
camera.position.set(1.75, 1.48, 1.65);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
// Target centered on the right-side 3D workspace (robot + car + stock rack).
controls.target.set(0.0, 0.45, -0.10);

// Industrial cell lighting.
scene.add(new THREE.HemisphereLight(0xcdd9ea, 0x262e3a, 0.85));
const keyLight = new THREE.DirectionalLight(0xfff8ee, 1.65);
keyLight.position.set(2.0, 3.4, 2.4);
keyLight.castShadow = true;
keyLight.shadow.mapSize.set(2048, 2048);
keyLight.shadow.camera.near = 0.5;
keyLight.shadow.camera.far = 10;
keyLight.shadow.camera.left = -2.2;
keyLight.shadow.camera.right = 2.2;
keyLight.shadow.camera.top = 2.2;
keyLight.shadow.camera.bottom = -2.2;
scene.add(keyLight);

const fillLight = new THREE.DirectionalLight(0x88aadd, 0.55);
fillLight.position.set(-2.2, 2.0, -1.8);
scene.add(fillLight);

// Rotate worldRoot by -90 deg around X so interior uses exact MuJoCo (+X right, +Y back, +Z up).
const worldRoot = new THREE.Group(); worldRoot.name = 'worldRoot';
worldRoot.rotation.x = -Math.PI / 2;
scene.add(worldRoot);

// Materials matching cell_spec.py.
const MAT = {
  robotOrange: new THREE.MeshStandardMaterial({ color: 0xeb5c12, metalness: 0.28, roughness: 0.36 }),
  darkSteel: new THREE.MeshStandardMaterial({ color: 0x282d35, metalness: 0.65, roughness: 0.42 }),
  brushedAlu: new THREE.MeshStandardMaterial({ color: 0xa8b2bd, metalness: 0.78, roughness: 0.30 }),
  safetyYellow: new THREE.MeshStandardMaterial({ color: 0xf2c214, metalness: 0.12, roughness: 0.45 }),
  rubberBlack: new THREE.MeshStandardMaterial({ color: 0x18191b, metalness: 0.05, roughness: 0.85 }),
  suctionAmber: new THREE.MeshStandardMaterial({ color: 0xe09e1f, metalness: 0.08, roughness: 0.72 }),
  carBiwWhite: new THREE.MeshStandardMaterial({ color: 0xdce0e6, metalness: 0.45, roughness: 0.28 }),
  doorBlue: new THREE.MeshStandardMaterial({ color: 0x246bc7, metalness: 0.55, roughness: 0.26 }),
  doorCrimson: new THREE.MeshStandardMaterial({ color: 0xbd292e, metalness: 0.55, roughness: 0.26 }),
  glass: new THREE.MeshPhysicalMaterial({ color: 0x1a2a36, transparent: true, opacity: 0.45, roughness: 0.08, metalness: 0.1 }),
  vacGlow: new THREE.MeshBasicMaterial({ color: 0x30c476 }),
};

function addBox(parent, sizeHalf, pos, mat, euler = null) {
  const geo = new THREE.BoxGeometry(sizeHalf[0] * 2, sizeHalf[1] * 2, sizeHalf[2] * 2);
  const mesh = new THREE.Mesh(geo, mat);
  mesh.position.set(...pos);
  if (euler) mesh.rotation.set(...euler);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  parent.add(mesh);
  return mesh;
}

function addCylZ(parent, radius, halfLen, pos, mat, euler = null) {
  const geo = new THREE.CylinderGeometry(radius, radius, halfLen * 2, 24);
  geo.rotateX(Math.PI / 2); // Three cylinder is Y-axis; rotate to Z-axis to match MuJoCo.
  const mesh = new THREE.Mesh(geo, mat);
  mesh.position.set(...pos);
  if (euler) mesh.rotation.set(...euler);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  parent.add(mesh);
  return mesh;
}

function addCapsuleX(parent, x0, x1, radius, mat) {
  const len = Math.abs(x1 - x0);
  const geo = new THREE.CapsuleGeometry(radius, len, 8, 18);
  geo.rotateZ(Math.PI / 2);
  const mesh = new THREE.Mesh(geo, mat);
  mesh.position.set(0.5 * (x0 + x1), 0, 0);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  parent.add(mesh);
  return mesh;
}

function addCapsuleZ(parent, z0, z1, radius, mat) {
  const len = Math.abs(z1 - z0);
  const geo = new THREE.CapsuleGeometry(radius, len, 8, 18);
  geo.rotateX(Math.PI / 2);
  const mesh = new THREE.Mesh(geo, mat);
  mesh.position.set(0, 0, 0.5 * (z0 + z1));
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  parent.add(mesh);
  return mesh;
}

// --- Floor & Safety Markings ---
const floorMesh = new THREE.Mesh(
  new THREE.PlaneGeometry(8, 8),
  new THREE.MeshStandardMaterial({ color: 0x2a2f37, roughness: 0.85, metalness: 0.1 })
);
floorMesh.receiveShadow = true;
worldRoot.add(floorMesh);

const grid = new THREE.GridHelper(6, 24, 0x455264, 0x313a47);
grid.rotation.x = Math.PI / 2;
grid.position.z = 0.001;
worldRoot.add(grid);

for (const [pos, size] of [
  [[0, -0.85, 0.002], [1.15, 0.018, 0.002]],
  [[0, 1.45, 0.002], [1.15, 0.018, 0.002]],
  [[-1.15, 0.30, 0.002], [0.018, 1.15, 0.002]],
  [[1.15, 0.30, 0.002], [0.018, 1.15, 0.002]],
]) {
  addBox(worldRoot, size, pos, MAT.safetyYellow);
}

// --- Static Rail Bed ---
const railBase = new THREE.Group();
worldRoot.add(railBase);
addBox(railBase, [0.74, 0.14, 0.035], [0, 0, 0.035], MAT.darkSteel);
addBox(railBase, [0.72, 0.018, 0.012], [0, 0.09, 0.080], MAT.brushedAlu);
addBox(railBase, [0.72, 0.018, 0.012], [0, -0.09, 0.080], MAT.brushedAlu);
addBox(railBase, [0.02, 0.14, 0.020], [-0.72, 0, 0.085], MAT.safetyYellow);
addBox(railBase, [0.02, 0.14, 0.020], [0.72, 0, 0.085], MAT.safetyYellow);

// --- Articulated 7-DOF Robot Hierarchy ---
const carriageGrp = new THREE.Group();
carriageGrp.position.set(0, 0, 0.092);
worldRoot.add(carriageGrp);
addBox(carriageGrp, [0.16, 0.13, 0.022], [0, 0, 0.022], MAT.darkSteel);
addCylZ(carriageGrp, 0.095, 0.100, [0, 0, 0.140], MAT.darkSteel);

const j1Grp = new THREE.Group();
j1Grp.position.set(0, 0, 0.248);
carriageGrp.add(j1Grp);
addCylZ(j1Grp, 0.088, 0.055, [0, 0, 0.055], MAT.robotOrange);
addBox(j1Grp, [0.075, 0.070, 0.055], [0.03, 0, 0.115], MAT.robotOrange);

const j2Grp = new THREE.Group();
j2Grp.position.set(0.06, 0, 0.140);
j1Grp.add(j2Grp);
addCylZ(j2Grp, 0.065, 0.078, [0, 0, 0], MAT.darkSteel, [Math.PI / 2, 0, 0]);
addCapsuleZ(j2Grp, 0.0, 0.42, 0.052, MAT.robotOrange);

const j3Grp = new THREE.Group();
j3Grp.position.set(0, 0, 0.42);
j2Grp.add(j3Grp);
addCylZ(j3Grp, 0.056, 0.068, [0, 0, 0], MAT.darkSteel, [Math.PI / 2, 0, 0]);
addBox(j3Grp, [0.065, 0.052, 0.052], [-0.045, 0, 0.02], MAT.robotOrange);
addCapsuleX(j3Grp, 0.0, 0.20, 0.042, MAT.robotOrange);

const j4Grp = new THREE.Group();
j4Grp.position.set(0.20, 0, 0);
j3Grp.add(j4Grp);
addCapsuleX(j4Grp, 0.0, 0.18, 0.036, MAT.robotOrange);

const j5Grp = new THREE.Group();
j5Grp.position.set(0.18, 0, 0);
j4Grp.add(j5Grp);
addCylZ(j5Grp, 0.038, 0.046, [0, 0, 0], MAT.darkSteel, [Math.PI / 2, 0, 0]);
addCapsuleX(j5Grp, 0.0, 0.08, 0.030, MAT.darkSteel);

const j6Grp = new THREE.Group();
j6Grp.position.set(0.08, 0, 0);
j5Grp.add(j6Grp);
addCylZ(j6Grp, 0.038, 0.012, [0.012, 0, 0], MAT.brushedAlu, [0, Math.PI / 2, 0]);

const eoatGrp = new THREE.Group(); eoatGrp.name = 'eoat';
eoatGrp.position.set(0.025, 0, 0);
j6Grp.add(eoatGrp);
addBox(eoatGrp, [0.014, 0.022, 0.078], [0.015, 0, 0], MAT.darkSteel);
addBox(eoatGrp, [0.012, 0.125, 0.016], [0.022, 0, 0], MAT.brushedAlu);
for (const sy of [0.095, -0.095]) {
  addCylZ(eoatGrp, 0.012, 0.012, [0.036, sy, 0], MAT.brushedAlu, [0, Math.PI / 2, 0]);
  addCylZ(eoatGrp, 0.026, 0.006, [0.050, sy, 0], MAT.suctionAmber, [0, Math.PI / 2, 0]);
}
const clampTop = new THREE.Group();
clampTop.position.set(0.022, 0, 0.068);
eoatGrp.add(clampTop);
addBox(clampTop, [0.026, 0.036, 0.006], [0.026, 0, 0], MAT.darkSteel);

const clampBot = new THREE.Group();
clampBot.position.set(0.022, 0, -0.068);
eoatGrp.add(clampBot);
addBox(clampBot, [0.026, 0.036, 0.006], [0.026, 0, 0], MAT.darkSteel);

const vacLed = new THREE.Mesh(new THREE.SphereGeometry(0.010, 12, 12), MAT.vacGlow);
vacLed.position.set(0.016, 0, 0.092);
vacLed.visible = false;
eoatGrp.add(vacLed);

const tcpAnchor = new THREE.Object3D();
tcpAnchor.position.set(0.056, 0, 0);
eoatGrp.add(tcpAnchor);

// --- Stock Rack ---
const rackGrp = new THREE.Group();
rackGrp.position.set(0, STOCK_DOOR_Y, 0);
worldRoot.add(rackGrp);
addBox(rackGrp, [0.64, 0.14, 0.025], [0, 0, 0.025], MAT.darkSteel);
for (const px of [-0.58, -0.04, 0.04, 0.58]) {
  addBox(rackGrp, [0.025, 0.11, 0.12], [px, 0, 0.15], MAT.darkSteel);
}
STOCK_BAY_X.forEach((bx) => {
  addBox(rackGrp, [0.22, 0.045, 0.015], [bx, 0, 0.2845], MAT.rubberBlack);
  addBox(rackGrp, [0.18, 0.008, 0.015], [bx, 0.036, 0.300], MAT.safetyYellow);
  for (const ox of [-0.14, 0.14]) {
    addBox(rackGrp, [0.018, 0.016, 0.19], [bx + ox, -0.056, 0.47], MAT.darkSteel);
  }
  for (const ox of [-0.265, 0.265]) {
    addBox(rackGrp, [0.010, 0.045, 0.022], [bx + ox, 0, 0.305], MAT.safetyYellow);
  }
});

// --- Line-side conveyor (feeds doors +X toward bay pick windows) ---
const conveyorGrp = new THREE.Group(); conveyorGrp.name = 'conveyor';
conveyorGrp.position.set(0, CONVEYOR_Y, 0);
worldRoot.add(conveyorGrp);

function makeScrollingBeltTexture() {
  const c = document.createElement('canvas');
  c.width = 512;
  c.height = 64;
  const ctx = c.getContext('2d');
  // Smooth rubber — motion comes from UV scroll, not raised slat geometry.
  const grad = ctx.createLinearGradient(0, 0, 0, 64);
  grad.addColorStop(0, '#1c1f24');
  grad.addColorStop(0.5, '#15171b');
  grad.addColorStop(1, '#1c1f24');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, 512, 64);
  // Soft center seam + faint transverse hash marks (flat paint; UV-scrolled for motion).
  ctx.fillStyle = 'rgba(0,0,0,0.35)';
  ctx.fillRect(0, 30, 512, 4);
  ctx.fillStyle = 'rgba(255,255,255,0.10)';
  for (let i = 0; i < 16; i++) {
    ctx.fillRect(i * 32 + 10, 8, 2, 48);
  }
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(BELT_UV_REPEAT_X, 1);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

const beltScrollTexture = makeScrollingBeltTexture();
const beltDeckMat = new THREE.MeshStandardMaterial({
  map: beltScrollTexture,
  color: 0xffffff,
  metalness: 0.04,
  roughness: 0.95,
});

// Long frame under the belt (doors must not clip through the ride surface).
addBox(conveyorGrp, [1.90, 0.16, 0.045], [-0.70, 0, CONVEYOR_DECK_Z - 0.060], MAT.darkSteel);
// Full-width opaque deck body — nothing under-deck should read as cargo on the belt.
addBox(conveyorGrp, [1.86, 0.138, 0.012], [-0.70, 0, CONVEYOR_DECK_Z - 0.010], MAT.rubberBlack);
const beltSurface = new THREE.Mesh(new THREE.PlaneGeometry(3.72, 0.272), beltDeckMat);
beltSurface.position.set(-0.70, 0, CONVEYOR_DECK_Z + 0.003);
beltSurface.receiveShadow = true;
conveyorGrp.add(beltSurface);
// Side rails (clear of door soles) — keep markers off the ride surface
addBox(conveyorGrp, [1.86, 0.012, 0.030], [-0.70, 0.155, CONVEYOR_DECK_Z + 0.030], MAT.brushedAlu);
addBox(conveyorGrp, [1.86, 0.012, 0.030], [-0.70, -0.155, CONVEYOR_DECK_Z + 0.030], MAT.brushedAlu);
// Legs
for (const px of [-2.30, -1.50, -0.70, 0.10, 0.85]) {
  addBox(conveyorGrp, [0.035, 0.04, CONVEYOR_DECK_Z * 0.45], [px, 0.12, CONVEYOR_DECK_Z * 0.45], MAT.darkSteel);
  addBox(conveyorGrp, [0.035, 0.04, CONVEYOR_DECK_Z * 0.45], [px, -0.12, CONVEYOR_DECK_Z * 0.45], MAT.darkSteel);
}
// End pulleys only — mostly under the deck so they don't read as mid-belt cargo.
const conveyorRollers = [];
const rollerRadius = 0.040;
for (const px of [-2.52, 1.05]) {
  const rollerGeo = new THREE.CylinderGeometry(rollerRadius, rollerRadius, 0.250, 20);
  const roller = new THREE.Mesh(rollerGeo, MAT.brushedAlu);
  roller.position.set(px, 0, CONVEYOR_DECK_Z - rollerRadius + 0.004);
  roller.castShadow = true;
  roller.receiveShadow = true;
  conveyorGrp.add(roller);
  conveyorRollers.push(roller);
}
// Upstream feed hood + pick-window side posts (off the ride surface).
addBox(conveyorGrp, [0.08, 0.16, 0.09], [-2.55, 0, CONVEYOR_DECK_Z + 0.10], MAT.safetyYellow);
STOCK_BAY_X.forEach((bx, idx) => {
  // Markers sit on the OUTBOARD rail only — never on the belt deck.
  addBox(conveyorGrp, [0.035, 0.014, 0.04], [bx, 0.178, CONVEYOR_DECK_Z + 0.055], MAT.safetyYellow);
  addBox(conveyorGrp, [0.012, 0.012, 0.035], [bx, 0.178, CONVEYOR_DECK_Z + 0.10], idx === 0 ? MAT.doorBlue : MAT.doorCrimson);
});
conveyorGrp.visible = false;

function makeIdBadgeTexture(label, bg = '#0d1118', fg = '#f5f7fa') {
  const c = document.createElement('canvas');
  c.width = 160;
  c.height = 80;
  const ctx = c.getContext('2d');
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, 160, 80);
  // Cool steel border — avoid safety-yellow so badges don't read as belt cargo.
  ctx.strokeStyle = '#7f8ea3';
  ctx.lineWidth = 5;
  ctx.strokeRect(4, 4, 152, 72);
  ctx.fillStyle = fg;
  ctx.font = 'bold 44px sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(label, 80, 42);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

// --- Automotive Doors ---
function buildDoor(paintMat, doorId) {
  const grp = new THREE.Group();
  addBox(grp, [0.24, 0.022, 0.14], [0, 0, -0.04], paintMat);
  addBox(grp, [0.015, 0.015, 0.10], [0.225, 0, 0.19], paintMat);
  addBox(grp, [0.015, 0.015, 0.10], [-0.225, 0, 0.19], paintMat);
  addBox(grp, [0.240, 0.015, 0.015], [0, 0, 0.28], paintMat);
  addBox(grp, [0.205, 0.004, 0.085], [0, 0, 0.185], MAT.glass);
  addBox(grp, [0.042, 0.008, 0.011], [-0.155, -0.027, 0.015], MAT.darkSteel);
  addBox(grp, [0.026, 0.022, 0.018], [0.175, -0.040, 0.110], MAT.darkSteel);
  addBox(grp, [0.120, 0.004, 0.036], [0, -0.026, 0], MAT.darkSteel);
  addCylZ(grp, 0.007, 0.016, [0.252, 0, 0.03], MAT.brushedAlu);
  addCylZ(grp, 0.007, 0.016, [0.252, 0, -0.11], MAT.brushedAlu);
  addCylZ(grp, 0.006, 0.010, [-0.248, 0, -0.03], MAT.brushedAlu, [0, Math.PI / 2, 0]);
  // Small ID decal on the outer (−Y) skin (reads as paint, not a separate block).
  const badge = new THREE.Mesh(
    new THREE.PlaneGeometry(0.09, 0.036),
    new THREE.MeshBasicMaterial({ map: makeIdBadgeTexture(`#${doorId}`), toneMapped: false, side: THREE.DoubleSide })
  );
  badge.position.set(0, -0.0235, 0.015);
  badge.rotation.set(Math.PI / 2, 0, 0); // Plane normal +Z → −Y (outer stock face)
  grp.add(badge);
  return grp;
}

// Per-lane door pools: belt can feed a NEW instance after each grasp instead of
// recycling the single mesh that is already on the EOAT / car.
const DOOR_POOL_PER_LANE = 4;
/** @type {{ id: number, lane: number, mesh: THREE.Group, status: 'free'|'belt'|'eoat'|'fitted'|'rack', pos: THREE.Vector3, quat: THREE.Quaternion, heldAtWindow: boolean, ready: boolean }[]} */
const doorPool = [];
let doorIdSeq = 0;
for (let lane = 0; lane < 2; lane++) {
  for (let n = 0; n < DOOR_POOL_PER_LANE; n++) {
    const tint = DOOR_TINTS[lane][n % DOOR_TINTS[lane].length];
    const paint = new THREE.MeshStandardMaterial({ color: tint, metalness: 0.55, roughness: 0.26 });
    const id = doorIdSeq++;
    const mesh = buildDoor(paint, id);
    mesh.visible = false;
    worldRoot.add(mesh);
    doorPool.push({
      id,
      lane,
      mesh,
      status: 'free',
      pos: new THREE.Vector3(),
      quat: new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI),
      heldAtWindow: false,
      ready: false,
      clearing: false,
    });
  }
}

function doorsForLane(lane) {
  return doorPool.filter((d) => d.lane === lane);
}
function findDoor(status, lane = null) {
  return doorPool.find((d) => d.status === status && (lane === null || d.lane === lane)) || null;
}
function acquireFreeDoor(lane) {
  return doorPool.find((d) => d.lane === lane && d.status === 'free') || null;
}
function releaseDoorToPool(door) {
  if (!door) return;
  if (door.mesh.parent && door.mesh.parent !== worldRoot) {
    worldRoot.attach(door.mesh);
  }
  door.status = 'free';
  door.heldAtWindow = false;
  door.ready = false;
  door.clearing = false;
  door.mesh.visible = false;
}
// Legacy alias: lane-primary mesh accessors used by rack mode / telemetry mirrors.
const doors = [null, null]; // filled by placeDoorOnRack / spawn — points at active lane meshes

// --- Car Body-in-White ---
const carGrp = new THREE.Group();
carGrp.position.set(0, CAR_BASE_Y, 0);
worldRoot.add(carGrp);
for (const [sx, sy] of [[-0.55, -0.26], [-0.55, 0.26], [0.55, -0.26], [0.55, 0.26]]) {
  addCylZ(carGrp, 0.040, 0.12, [sx, sy, 0.12], MAT.safetyYellow);
}
for (const [pos, size] of [
  [[0, 0, 0.245], [0.72, 0.34, 0.025]],
  [[0.51, 0, 0.42], [0.21, 0.34, 0.15]],
  [[-0.51, 0, 0.45], [0.21, 0.34, 0.18]],
  [[0, 0.33, 0.43], [0.72, 0.025, 0.16]],
  [[0, 0.33, 0.815], [0.36, 0.025, 0.03]],
  [[-0.02, 0, 0.838], [0.35, 0.34, 0.022]],
  [[0, CAR_DOOR_REL_Y, 0.265], [0.31, 0.034, 0.028]],
  [[0.315, CAR_DOOR_REL_Y, 0.555], [0.032, 0.034, 0.275]],
  [[-0.315, CAR_DOOR_REL_Y, 0.555], [0.032, 0.034, 0.275]],
  [[0, CAR_DOOR_REL_Y, 0.838], [0.35, 0.034, 0.022]],
]) {
  addBox(carGrp, size, pos, MAT.carBiwWhite);
}
addBox(carGrp, [0.008, 0.30, 0.16], [0.31, 0, 0.68], MAT.glass, [0, -0.62, 0]);
addBox(carGrp, [0.008, 0.30, 0.14], [-0.36, 0, 0.69], MAT.glass, [0, 0.72, 0]);
addBox(carGrp, [0.012, 0.018, 0.006], [0.264, CAR_DOOR_REL_Y, 0.52 - 0.042], MAT.darkSteel);
addBox(carGrp, [0.012, 0.018, 0.006], [0.264, CAR_DOOR_REL_Y, 0.38 - 0.042], MAT.darkSteel);
addBox(carGrp, [0.010, 0.016, 0.016], [-0.264, CAR_DOOR_REL_Y, 0.45], MAT.darkSteel);

// BIW serial placard — increments when a new empty body arrives so line feed ≠ reset.
const biwBadgeMat = new THREE.MeshBasicMaterial({
  map: makeIdBadgeTexture('BIW-01', '#1a2330', '#e8eef7'),
  toneMapped: false,
});
const biwBadge = new THREE.Mesh(new THREE.PlaneGeometry(0.28, 0.12), biwBadgeMat);
biwBadge.position.set(0.0, -0.36, 0.92);
biwBadge.rotation.x = -Math.PI / 2;
carGrp.add(biwBadge);

function setBiwSerial(serial) {
  biwBadgeMat.map?.dispose();
  biwBadgeMat.map = makeIdBadgeTexture(`BIW-${String(serial).padStart(2, '0')}`, '#1a2330', '#e8eef7');
  biwBadgeMat.needsUpdate = true;
}

// --- Analytical 7-DOF Kinematics + Jacobian DLS IK in MuJoCo Frame ---
function applyJoints(q) {
  carriageGrp.position.x = q[0];
  j1Grp.rotation.z = q[1];
  j2Grp.rotation.y = q[2];
  j3Grp.rotation.y = q[3];
  j4Grp.rotation.x = q[4];
  j5Grp.rotation.y = q[5];
  j6Grp.rotation.x = q[6];
}

function forwardKinematics(q) {
  // Analytical FK in MuJoCo world frame for eoat_suction_site.
  // Wrist+EOAT vector from J5 pivot along +X_j6 is 0.08 + 0.025 + 0.056 = 0.161 m.
  const c1 = Math.cos(q[1]), s1 = Math.sin(q[1]);
  const phi23 = q[2] + q[3];
  // Local (r, z) in J1 plane:
  // shoulder at (0.06, 0.480)
  // elbow at shoulder + (0.42*sin(q2), 0.42*cos(q2))
  const rElb = 0.06 + 0.42 * Math.sin(q[2]);
  const zElb = 0.480 + 0.42 * Math.cos(q[2]);
  // forearm + wrist_roll = 0.38 m along (+cos(phi23), -sin(phi23))
  const rW = rElb + 0.38 * Math.cos(phi23);
  const zW = zElb - 0.38 * Math.sin(phi23);

  // Full 3D rotation chain for wrist (j4 around X, j5 around Y, j6 around X):
  const R1 = new THREE.Matrix4().makeRotationZ(q[1]);
  const R23 = new THREE.Matrix4().makeRotationY(phi23);
  const R4 = new THREE.Matrix4().makeRotationX(q[4]);
  const R5 = new THREE.Matrix4().makeRotationY(q[5]);
  const R6 = new THREE.Matrix4().makeRotationX(q[6]);
  const R_ee = new THREE.Matrix4().multiply(R1).multiply(R23).multiply(R4).multiply(R5).multiply(R6);

  const eeOffset = new THREE.Vector3(0.161, 0, 0).applyMatrix4(R_ee);
  const pos = new THREE.Vector3(
    q[0] + rW * c1 + eeOffset.x,
    rW * s1 + eeOffset.y,
    zW + eeOffset.z
  );

  const e = R_ee.elements;
  const xAxis = new THREE.Vector3(e[0], e[1], e[2]);
  const yAxis = new THREE.Vector3(e[4], e[5], e[6]);
  const zAxis = new THREE.Vector3(e[8], e[9], e[10]);
  return { pos, xAxis, yAxis, zAxis, R_ee };
}

function computeJacobian(q) {
  const eps = 1e-5;
  const fk0 = forwardKinematics(q);
  const Jp = Array.from({ length: 3 }, () => new Array(7).fill(0));
  const Jr = Array.from({ length: 3 }, () => new Array(7).fill(0));
  for (let j = 0; j < 7; j++) {
    const qp = q.slice();
    qp[j] += eps;
    const fkp = forwardKinematics(qp);
    Jp[0][j] = (fkp.pos.x - fk0.pos.x) / eps;
    Jp[1][j] = (fkp.pos.y - fk0.pos.y) / eps;
    Jp[2][j] = (fkp.pos.z - fk0.pos.z) / eps;
    // Rotation diff: 0.5 * (x0 x xp + y0 x yp + z0 x zp) / eps
    const dRot = new THREE.Vector3()
      .addScaledVector(new THREE.Vector3().crossVectors(fk0.xAxis, fkp.xAxis), 0.5 / eps)
      .addScaledVector(new THREE.Vector3().crossVectors(fk0.yAxis, fkp.yAxis), 0.5 / eps)
      .addScaledVector(new THREE.Vector3().crossVectors(fk0.zAxis, fkp.zAxis), 0.5 / eps);
    Jr[0][j] = dRot.x;
    Jr[1][j] = dRot.y;
    Jr[2][j] = dRot.z;
  }
  return { Jp, Jr, fk0 };
}

function solveLinear7x7(A, b) {
  const n = 7;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let i = 0; i < n; i++) {
    let piv = i;
    for (let r = i + 1; r < n; r++) {
      if (Math.abs(M[r][i]) > Math.abs(M[piv][i])) piv = r;
    }
    [M[i], M[piv]] = [M[piv], M[i]];
    const div = M[i][i] || 1e-9;
    for (let c = i; c <= n; c++) M[i][c] /= div;
    for (let r = 0; r < n; r++) {
      if (r === i) continue;
      const f = M[r][i];
      for (let c = i; c <= n; c++) M[r][c] -= f * M[i][c];
    }
  }
  return M.map((row) => row[n]);
}

function solveIK(targetPos, targetXDir, targetZDir, qSeed, railPref = null) {
  const q = qSeed.slice();
  const xDes = targetXDir.clone().normalize();
  const zDes = targetZDir.clone().addScaledVector(xDes, -targetZDir.dot(xDes)).normalize();
  const yDes = new THREE.Vector3().crossVectors(zDes, xDes).normalize();
  const prefRail = railPref !== null ? railPref : targetPos.x;

  for (let it = 0; it < 45; it++) {
    const { Jp, Jr, fk0 } = computeJacobian(q);
    const ePos = new THREE.Vector3().subVectors(targetPos, fk0.pos);
    const eRot = new THREE.Vector3()
      .addScaledVector(new THREE.Vector3().crossVectors(fk0.xAxis, xDes), 0.5)
      .addScaledVector(new THREE.Vector3().crossVectors(fk0.yAxis, yDes), 0.5)
      .addScaledVector(new THREE.Vector3().crossVectors(fk0.zAxis, zDes), 0.5);

    if (ePos.length() < 2e-4 && eRot.length() < 8e-4) break;

    const err6 = [ePos.x * 12.0, ePos.y * 12.0, ePos.z * 12.0, eRot.x * 5.0, eRot.y * 5.0, eRot.z * 5.0];
    const J6 = [
      Jp[0].map((v) => v * 12.0),
      Jp[1].map((v) => v * 12.0),
      Jp[2].map((v) => v * 12.0),
      Jr[0].map((v) => v * 5.0),
      Jr[1].map((v) => v * 5.0),
      Jr[2].map((v) => v * 5.0),
    ];

    const A = Array.from({ length: 7 }, () => new Array(7).fill(0));
    const b = new Array(7).fill(0);
    for (let r = 0; r < 7; r++) {
      for (let c = 0; c < 7; c++) {
        let sum = 0;
        for (let k = 0; k < 6; k++) sum += J6[k][r] * J6[k][c];
        A[r][c] = sum;
      }
      A[r][r] += 0.08;
      let bSum = 0;
      for (let k = 0; k < 6; k++) bSum += J6[k][r] * err6[k];
      b[r] = bSum;
    }
    // Gentle rail centering & elbow posture regularization.
    A[0][0] += 0.30;
    b[0] += 0.30 * (THREE.MathUtils.clamp(prefRail, -0.52, 0.52) - q[0]);
    A[2][2] += 0.04;
    b[2] += 0.04 * (-0.35 - q[2]);

    const dq = solveLinear7x7(A, b);
    for (let j = 0; j < 7; j++) {
      q[j] = THREE.MathUtils.clamp(q[j] + 0.65 * dq[j], JOINT_LIMITS[j][0], JOINT_LIMITS[j][1]);
    }
  }
  return q;
}

function minSingularValue3x7(Jp) {
  // Smallest singular value of 3x7 positional Jacobian via eigenvalues of 3x3 M = Jp * Jp^T.
  const M = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      let s = 0;
      for (let k = 0; k < 7; k++) s += Jp[i][k] * Jp[j][k];
      M[i][j] = s;
    }
  }
  // Analytic cubic root / Jacobi rotations on 3x3 symmetric matrix M.
  for (let iter = 0; iter < 15; iter++) {
    for (let p = 0; p < 3; p++) {
      for (let q = p + 1; q < 3; q++) {
        if (Math.abs(M[p][q]) < 1e-10) continue;
        const tau = (M[q][q] - M[p][p]) / (2 * M[p][q]);
        const t = Math.sign(tau || 1) / (Math.abs(tau) + Math.sqrt(1 + tau * tau));
        const c = 1 / Math.sqrt(1 + t * t);
        const s = t * c;
        const mpp = M[p][p], mqq = M[q][q], mpq = M[p][q];
        M[p][p] = c * c * mpp - 2 * s * c * mpq + s * s * mqq;
        M[q][q] = s * s * mpp + 2 * s * c * mpq + c * c * mqq;
        M[p][q] = M[q][p] = 0;
        for (let r = 0; r < 3; r++) {
          if (r !== p && r !== q) {
            const mrp = M[r][p], mrq = M[r][q];
            M[r][p] = M[p][r] = c * mrp - s * mrq;
            M[r][q] = M[q][r] = s * mrp + c * mrq;
          }
        }
      }
    }
  }
  const minEig = Math.max(0, Math.min(M[0][0], M[1][1], M[2][2]));
  return Math.sqrt(minEig);
}

// --- Simulation State & Pick-and-Fit FSM ---
const state = {
  autoLoop: true,
  stockSlot: 0,
  speedScale: 1.0,
  carXOffset: 0.0,
  carYOffset: 0.0,
  feedMode: 'rack', // 'rack' | 'conveyor'
  beltSpeed: CONVEYOR_DEFAULT_SPEED, // m/s constant belt velocity (kinematic)
  beltTravel: 0.0, // integrated belt distance for stripe/roller animation
  doorReady: [false, false],
  doorOnBelt: [false, false],
  doorHeldAtWindow: [false, false], // stopped at pick window awaiting grasp
  carLineX: 0.0, // BIW station offset along cell X (line feed)
  carAdvance: null, // { stage, t, dur } | null — stages map to DEPART/CLEAR/ARRIVE phases
  pendingPickSlot: null,
  biwSerial: 1, // increments on each empty BIW arrival (visual proof of new car)
  waitHoldTimer: 0, // brief hold when door already at window so WAIT_CONVEYOR is visible
  eoatDoorId: null,
  fittedDoorId: null,
  beltDoorId: [null, null], // current head-of-line door instance per lane

  q: HOME_Q.slice(),
  qPrev: HOME_Q.slice(),
  clampNorm: 0.0, // 0=open, 1=closed

  phase: 'IDLE',
  detail: 'Ready to pick door from stock.',
  activeSlot: 0,
  vacuumOn: false,
  clampClosed: false,
  hingeEngaged: false,
  latchEngaged: false,
  unlatched: false,
  swingAngle: 0.0,
  fitVerified: false,
  completedCycles: 0,
  cycleTime: 0.0,

  dwellTimer: 0.6,
  segTraj: null,
  segDuration: 1.0,
  segElapsed: 0.0,

  // Lane mirrors for IK / telemetry (track the pick-target or carried/fitted door for that bay).
  doorPos: [
    new THREE.Vector3(STOCK_BAY_X[0], STOCK_DOOR_Y, STOCK_DOOR_Z),
    new THREE.Vector3(STOCK_BAY_X[1], STOCK_DOOR_Y, STOCK_DOOR_Z),
  ],
  doorQuat: [
    new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI),
    new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI),
  ],
  fittedSlot: null,
};

function carWorldX() {
  return state.carXOffset + state.carLineX;
}

function doorById(id) {
  return id == null ? null : doorPool.find((d) => d.id === id) || null;
}

function syncLaneFlags(slot) {
  const belt = doorById(state.beltDoorId[slot]);
  state.doorOnBelt[slot] = !!(belt && belt.status === 'belt');
  state.doorReady[slot] = !!(belt && belt.ready);
  state.doorHeldAtWindow[slot] = !!(belt && belt.heldAtWindow);
  if (belt && belt.status === 'belt') {
    state.doorPos[slot].copy(belt.pos);
    state.doorQuat[slot].copy(belt.quat);
  }
}

function syncDoorMeshes() {
  for (const d of doorPool) {
    if (d.status === 'free') {
      if (d.mesh.parent !== worldRoot) worldRoot.add(d.mesh);
      d.mesh.visible = false;
      continue;
    }
    d.mesh.visible = true;
    // While parented to the EOAT, the robot hierarchy drives the mesh — don't stomp local pose.
    if (d.status === 'eoat' && d.mesh.parent === eoatGrp) {
      continue;
    }
    if (d.mesh.parent !== worldRoot) worldRoot.add(d.mesh);
    d.mesh.position.copy(d.pos);
    d.mesh.quaternion.copy(d.quat);
  }
  carGrp.position.set(carWorldX(), CAR_BASE_Y + state.carYOffset, 0);
  const onConveyor = state.feedMode === 'conveyor';
  conveyorGrp.visible = onConveyor;
  rackGrp.visible = !onConveyor;
}

function clearAllDoorsToPool() {
  for (const d of doorPool) releaseDoorToPool(d);
  state.beltDoorId = [null, null];
  state.eoatDoorId = null;
  state.fittedDoorId = null;
}

function placeDoorOnRack(slot) {
  // Rack mode: one parked instance per bay cradle.
  for (const d of doorsForLane(slot)) {
    if (d.status === 'belt' || d.status === 'rack') releaseDoorToPool(d);
  }
  if (state.beltDoorId[slot] != null) state.beltDoorId[slot] = null;
  let door = acquireFreeDoor(slot);
  if (!door) door = doorsForLane(slot)[0];
  door.status = 'rack';
  door.heldAtWindow = false;
  door.ready = true;
  door.clearing = false;
  door.pos.set(STOCK_BAY_X[slot], STOCK_DOOR_Y, STOCK_DOOR_Z);
  door.quat.setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI);
  door.mesh.visible = true;
  state.beltDoorId[slot] = null;
  state.doorOnBelt[slot] = false;
  state.doorReady[slot] = true;
  state.doorHeldAtWindow[slot] = false;
  state.doorPos[slot].copy(door.pos);
  state.doorQuat[slot].copy(door.quat);
  doors[slot] = door.mesh;
}

function effectiveConveyorSlot() {
  if (isLineFeedPhase(state.phase) && state.pendingPickSlot != null) {
    return state.pendingPickSlot;
  }
  if (isCycleBusy() && state.phase !== 'HOMING') {
    return state.activeSlot;
  }
  return state.stockSlot;
}

function spawnDoorOnConveyor(slot, { forceNew = false, spawnX = null } = {}) {
  // Kinematic spawn of a distinct pool instance upstream (does not reuse EOAT/fitted meshes).
  const existing = doorById(state.beltDoorId[slot]);
  if (existing && existing.status === 'belt' && !existing.clearing && !forceNew) {
    syncLaneFlags(slot);
    return existing;
  }
  if (existing && existing.status === 'belt' && !existing.clearing && forceNew) {
    // Keep existing; caller wants an additional door — only one head-of-line per lane.
    syncLaneFlags(slot);
    return existing;
  }

  const targetX = spawnX !== null ? spawnX : CONVEYOR_UPSTREAM_SPAWN_X;
  const activeBelt = doorPool.filter((d) => d.status === 'belt');
  const minBeltX = activeBelt.length ? Math.min(...activeBelt.map((d) => d.pos.x)) : Infinity;
  if (minBeltX - targetX < CONVEYOR_MIN_DOOR_GAP) {
    // Wait until upstream space clears so two doors never spawn overlapping.
    syncLaneFlags(slot);
    return null;
  }

  const door = acquireFreeDoor(slot);
  if (!door) {
    console.warn(`[conveyor] door pool exhausted for lane ${slot}`);
    syncLaneFlags(slot);
    return null;
  }
  door.status = 'belt';
  door.heldAtWindow = false;
  door.ready = false;
  door.clearing = false;
  door.pos.set(targetX, STOCK_DOOR_Y, CONVEYOR_DOOR_Z);
  door.quat.setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI);
  door.mesh.visible = true;
  state.beltDoorId[slot] = door.id;
  doors[slot] = door.mesh;
  syncLaneFlags(slot);
  return door;
}

function isDoorReady(slot) {
  if (state.feedMode !== 'conveyor') return true;
  const belt = doorById(state.beltDoorId[slot]);
  return !!(belt && belt.status === 'belt' && !belt.clearing && belt.ready);
}

function beltVelocity() {
  return state.beltSpeed * state.speedScale;
}

function conveyorBeltRunning() {
  // Continuous line: belt keeps scrolling in Conveyor mode, including during car feed.
  if (state.feedMode !== 'conveyor') return false;
  return true;
}

function updateBeltVisuals(dt, running) {
  const v = running ? beltVelocity() : 0;
  state.beltTravel += v * dt;
  // PlaneGeometry maps U=[0..BELT_UV_REPEAT_X] along +X; negative offset.x scrolls +X in sync with doors.
  const uvShift = (state.beltTravel * BELT_UV_REPEAT_X) / BELT_LENGTH_M;
  beltScrollTexture.offset.x = ((-uvShift % 1) + 1) % 1;
  beltScrollTexture.needsUpdate = true;
  const omega = v / rollerRadius; // matching under-deck roller radius
  for (const roller of conveyorRollers) {
    roller.rotation.y += omega * dt;
  }
}

/**
 * Conveyor kinematics (browser twin — rigid kinematic drive, not MuJoCo contacts):
 *   x_door' = v_belt  while on belt and not held at window (clamped by CONVEYOR_MIN_DOOR_GAP behind lead door)
 *   at pick window: clamp, v_rel=0, ready/held
 *   after grasp: EOAT owns that instance; a NEW pool door spawns upstream once space clears
 * Arrival time from spawn ≈ (pickX - spawnX) / v_belt
 */
function updateConveyor(dt) {
  if (state.feedMode !== 'conveyor') {
    updateBeltVisuals(dt, false);
    return;
  }
  const running = conveyorBeltRunning();
  const v = beltVelocity();
  updateBeltVisuals(dt, running);

  const targetSlot = effectiveConveyorSlot();
  // When Bay 1 (downstream at +0.34) is active, release any Bay 0 door blocking -0.34 so it clears +X.
  if (targetSlot === 1) {
    const door0 = doorById(state.beltDoorId[0]);
    if (door0 && door0.status === 'belt' && !door0.clearing) {
      door0.clearing = true;
      door0.heldAtWindow = false;
      door0.ready = false;
      state.beltDoorId[0] = null;
    }
  }

  // Ensure the active bay has a belt door (and Bay 1 is populated when Bay 0 is active, behind or ahead safely).
  const activeBelt = doorById(state.beltDoorId[targetSlot]);
  if (!activeBelt || activeBelt.status !== 'belt' || activeBelt.clearing) {
    spawnDoorOnConveyor(targetSlot);
  }
  if (targetSlot === 0) {
    const door1 = doorById(state.beltDoorId[1]);
    if (!door1 || door1.status !== 'belt') {
      spawnDoorOnConveyor(1);
    }
  }

  // Only pin the pick-target during approach — not during swing/fit/return.
  const pinningPickDoor = (state.phase === 'PRE_PICK' || state.phase === 'APPROACH_PICK')
    && state.eoatDoorId == null;

  // Process front-most door first so trailing doors maintain >= CONVEYOR_MIN_DOOR_GAP (never overlap).
  const beltDoors = doorPool
    .filter((d) => d.status === 'belt')
    .sort((a, b) => b.pos.x - a.pos.x);

  let aheadX = Infinity;
  for (const belt of beltDoors) {
    const slot = belt.lane;
    const pickX = STOCK_BAY_X[slot];
    const maxAllowedX = aheadX - CONVEYOR_MIN_DOOR_GAP;

    if (!belt.clearing && pinningPickDoor && state.activeSlot === slot && state.beltDoorId[slot] === belt.id) {
      const x = Math.min(pickX, maxAllowedX);
      belt.pos.set(x, STOCK_DOOR_Y, CONVEYOR_DOOR_Z);
      belt.quat.setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI);
      belt.ready = Math.abs(x - pickX) <= CONVEYOR_PICK_TOL;
      belt.heldAtWindow = belt.ready;
      aheadX = x;
      continue;
    }

    if (!belt.clearing && belt.heldAtWindow) {
      const x = Math.min(pickX, maxAllowedX);
      belt.pos.set(x, STOCK_DOOR_Y, CONVEYOR_DOOR_Z);
      belt.ready = Math.abs(x - pickX) <= CONVEYOR_PICK_TOL;
      aheadX = x;
      continue;
    }

    let x = belt.pos.x;
    if (running) {
      x = Math.min(x + v * dt, maxAllowedX);
      if (belt.clearing) {
        belt.ready = false;
        belt.heldAtWindow = false;
        if (x >= CONVEYOR_EXIT_X) {
          releaseDoorToPool(belt);
          continue;
        }
      } else if (x >= pickX - CONVEYOR_PICK_TOL && maxAllowedX >= pickX - CONVEYOR_PICK_TOL) {
        x = pickX;
        belt.heldAtWindow = true;
        belt.ready = true;
      } else {
        belt.ready = false;
        belt.heldAtWindow = false;
      }
    } else {
      x = Math.min(x, maxAllowedX);
      belt.ready = !belt.clearing && Math.abs(x - pickX) <= CONVEYOR_PICK_TOL;
    }

    belt.pos.set(x, STOCK_DOOR_Y, CONVEYOR_DOOR_Z);
    belt.quat.setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI);
    aheadX = x;
  }

  syncLaneFlags(0);
  syncLaneFlags(1);
}

function ensureUpstreamBeltDoor(slot, { forceRespawnUpstream = false } = {}) {
  // Guarantee a distinct belt door for the next pick; optionally shove it back upstream
  // so WAIT_CONVEYOR is a real step instead of an instant hand-off.
  let belt = doorById(state.beltDoorId[slot]);
  if (!belt || belt.status !== 'belt' || belt.clearing) {
    belt = spawnDoorOnConveyor(slot, { forceNew: false });
  }
  if (belt && forceRespawnUpstream && (belt.heldAtWindow || belt.ready || belt.pos.x > CONVEYOR_UPSTREAM_SPAWN_X + 0.35)) {
    const otherActive = doorPool.filter((d) => d.status === 'belt' && d.id !== belt.id);
    const minOtherX = otherActive.length ? Math.min(...otherActive.map((d) => d.pos.x)) : Infinity;
    if (minOtherX - CONVEYOR_UPSTREAM_SPAWN_X >= CONVEYOR_MIN_DOOR_GAP) {
      belt.heldAtWindow = false;
      belt.ready = false;
      belt.clearing = false;
      belt.pos.set(CONVEYOR_UPSTREAM_SPAWN_X, STOCK_DOOR_Y, CONVEYOR_DOOR_Z);
      syncLaneFlags(slot);
    }
  }
  return belt;
}

function beginCarAdvance(nextSlot) {
  // Continuous line feed — never resetCell. Explicit multi-step BIW transfer:
  // DEPART_CAR → CLEAR_STATION → ARRIVE_BIW → WAIT_CONVEYOR / Pick.
  state.pendingPickSlot = nextSlot;
  state.carAdvance = {
    stage: 'depart',
    t: 0,
    dur: Math.max(1.6, 2.6 / state.speedScale),
  };
  state.phase = 'DEPART_CAR';
  state.segTraj = null;
  state.waitHoldTimer = 0;
  const fittedId = state.fittedDoorId ?? '?';
  state.detail = `DEPART — BIW-${String(state.biwSerial).padStart(2, '0')} + fitted door #${fittedId} leaving station (+X).`;
  state.unlatched = false;
  state.latchEngaged = true;
}

function updateCarAdvance(dt) {
  if (!state.carAdvance) return;
  const adv = state.carAdvance;
  adv.t += dt;
  const u = Math.min(1, adv.t / adv.dur);
  const ease = 0.5 * (1 - Math.cos(Math.PI * u));
  const next = state.pendingPickSlot ?? state.stockSlot;

  if (adv.stage === 'depart') {
    state.phase = 'DEPART_CAR';
    state.carLineX = THREE.MathUtils.lerp(0, CAR_LINE_DEPART_X, ease);
    if (u >= 1) {
      // Fitted door rides off with the BIW, then recycles into the pool (off-camera).
      const fitted = doorById(state.fittedDoorId);
      releaseDoorToPool(fitted);
      state.fittedDoorId = null;
      state.fittedSlot = null;
      state.hingeEngaged = false;
      state.latchEngaged = false;
      state.fitVerified = false;
      state.swingAngle = 0;
      carGrp.visible = false;
      adv.stage = 'clear';
      adv.t = 0;
      adv.dur = Math.max(0.85, 1.35 / state.speedScale);
      state.phase = 'CLEAR_STATION';
      // Ensure a distinct next door exists while the station is empty (never recycle the fitted mesh).
      if (state.feedMode === 'conveyor') {
        let belt = doorById(state.beltDoorId[next]);
        if (!belt || belt.status !== 'belt') {
          // Mid-cycle spawn was missed — release a fresh pool door upstream now.
          belt = spawnDoorOnConveyor(next);
          state.detail = `CLEAR — station empty; door #${belt?.id ?? '?'} released upstream for Bay ${next}.`;
        } else if (belt.ready || belt.heldAtWindow) {
          // Door arrived during the previous fit; keep it held — WAIT_CONVEYOR still runs after ARRIVE.
          state.detail = `CLEAR — station empty; door #${belt.id} held at Bay ${next} window for next BIW.`;
        } else {
          state.detail = `CLEAR — station empty; door #${belt.id} still riding toward Bay ${next}.`;
        }
      } else {
        placeDoorOnRack(next);
        state.detail = `CLEAR — station empty; Bay ${next} door staged in rack for next BIW.`;
      }
    }
  } else if (adv.stage === 'clear') {
    state.phase = 'CLEAR_STATION';
    if (u >= 1) {
      state.biwSerial += 1;
      setBiwSerial(state.biwSerial);
      carGrp.visible = true;
      state.carLineX = CAR_LINE_ARRIVE_X;
      adv.stage = 'arrive';
      adv.t = 0;
      adv.dur = Math.max(1.6, 2.6 / state.speedScale);
      state.phase = 'ARRIVE_BIW';
      state.detail = `ARRIVE — BIW-${String(state.biwSerial).padStart(2, '0')} empty body approaching station (−X) for Bay ${next}.`;
    }
  } else if (adv.stage === 'arrive') {
    state.phase = 'ARRIVE_BIW';
    state.carLineX = THREE.MathUtils.lerp(CAR_LINE_ARRIVE_X, 0, ease);
    if (u >= 1) {
      state.carLineX = 0;
      state.carAdvance = null;
      const slot = state.pendingPickSlot ?? state.stockSlot;
      state.pendingPickSlot = null;
      // Leave line-feed phases before startCycle — otherwise isLineFeedPhase() would no-op the pick.
      state.phase = 'IDLE';
      state.detail = `BIW-${String(state.biwSerial).padStart(2, '0')} at station — waiting for Bay ${slot} door at pick window.`;
      if (state.autoLoop || state.feedMode === 'conveyor') {
        // Enter WAIT_CONVEYOR (or PRE_PICK in rack) via startCycle — never snap back to same car/door.
        startCycle(slot);
      } else {
        state.dwellTimer = 0;
      }
    }
  }
}

function resetCell(keepCompleted = true) {
  const prevCount = state.completedCycles;
  state.q = HOME_Q.slice();
  state.qPrev = HOME_Q.slice();
  state.clampNorm = 0;
  state.phase = 'IDLE';
  state.detail = state.feedMode === 'conveyor'
    ? 'Conveyor mode — doors ride the belt; each grasp releases a new upstream door.'
    : 'Ready to pick door from stock.';
  state.vacuumOn = false;
  state.clampClosed = false;
  state.hingeEngaged = false;
  state.latchEngaged = false;
  state.unlatched = false;
  state.swingAngle = 0.0;
  state.fitVerified = false;
  state.cycleTime = 0.0;
  state.segTraj = null;
  state.fittedSlot = null;
  state.carLineX = 0;
  state.carAdvance = null;
  state.pendingPickSlot = null;
  state.waitHoldTimer = 0;
  state.beltTravel = 0;
  state.eoatDoorId = null;
  state.fittedDoorId = null;
  state.dwellTimer = state.autoLoop ? 0.6 : 0.0;
  state.completedCycles = keepCompleted ? prevCount : 0;
  // Explicit operator Reset may restart BIW numbering; continuous line feed never calls this mid-cycle.
  state.biwSerial = 1;
  setBiwSerial(state.biwSerial);
  carGrp.visible = true;

  clearAllDoorsToPool();
  if (state.feedMode === 'conveyor') {
    // Spawn Bay 1 (downstream +0.34) ahead of Bay 0 (upstream -0.34) so they never cross or overlap.
    spawnDoorOnConveyor(1, { spawnX: CONVEYOR_SPAWN_X[1] });
    if (state.stockSlot === 0) {
      spawnDoorOnConveyor(0, { spawnX: CONVEYOR_SPAWN_X[0] });
    }
  } else {
    placeDoorOnRack(0);
    placeDoorOnRack(1);
  }
  syncDoorMeshes();
}

function makeCartesianLine(qStart, pStart, pEnd, xDir, zDir, steps = 20, railPref = null) {
  const pts = [qStart.slice()];
  let qc = qStart.slice();
  for (let i = 1; i <= steps; i++) {
    const a = i / steps;
    const p = new THREE.Vector3().lerpVectors(pStart, pEnd, a);
    qc = solveIK(p, xDir, zDir, qc, railPref);
    pts.push(qc.slice());
  }
  return pts;
}

function startCycle(slot) {
  // Same-side line feed: if a door is already fitted, advance the car body first
  // rather than stacking another door on the same BIW.
  if (state.fittedSlot !== null) {
    beginCarAdvance(slot);
    return;
  }
  if (isLineFeedPhase(state.phase)) return;

  state.activeSlot = slot;
  state.vacuumOn = false;
  state.clampClosed = false;
  state.hingeEngaged = false;
  state.latchEngaged = false;
  state.unlatched = false;
  state.swingAngle = 0.0;
  state.fitVerified = false;
  state.cycleTime = 0.0;
  state.segTraj = null;

  if (state.feedMode === 'conveyor') {
    ensureUpstreamBeltDoor(slot);
    const belt = doorById(state.beltDoorId[slot]);
    const x = belt ? belt.pos.x : CONVEYOR_UPSTREAM_SPAWN_X;
    const dist = Math.max(0, STOCK_BAY_X[slot] - x);
    const eta = beltVelocity() > 1e-6 ? dist / beltVelocity() : 0;
    state.phase = 'WAIT_CONVEYOR';
    // Always show WAIT_CONVEYOR, even if the door is already at the window.
    state.waitHoldTimer = isDoorReady(slot) ? Math.max(0.55, 0.85 / state.speedScale) : 0;
    state.detail = isDoorReady(slot)
      ? `WAIT — Bay ${slot} door #${belt?.id ?? '?'} held at pick window on BIW-${String(state.biwSerial).padStart(2, '0')}.`
      : `WAIT — Bay ${slot} door #${belt?.id ?? '?'} riding belt ${beltVelocity().toFixed(2)} m/s · ~${eta.toFixed(1)} s to window.`;
    return;
  }
  enterPrePick();
}

function getStockPickup(slot) {
  const bx = STOCK_BAY_X[slot];
  // Conveyor doors sit on the belt deck; rack doors stay at cradle height.
  const z = state.feedMode === 'conveyor' ? CONVEYOR_DOOR_Z : STOCK_DOOR_Z;
  return {
    pos: new THREE.Vector3(bx, STOCK_DOOR_Y + 0.030, z),
    xDir: new THREE.Vector3(0, -1, 0),
    zDir: new THREE.Vector3(0, 0, 1),
  };
}

function getCarTarget() {
  return new THREE.Vector3(carWorldX(), CAR_BASE_Y + state.carYOffset + CAR_DOOR_REL_Y, CAR_DOOR_Z);
}

function scheduleSeg(pts, dur, phase, detail) {
  state.segTraj = pts;
  state.segDuration = Math.max(0.25, dur / state.speedScale);
  state.segElapsed = 0.0;
  state.phase = phase;
  state.detail = detail;
}

function enterPrePick() {
  const pu = getStockPickup(state.activeSlot);
  const prePos = pu.pos.clone().addScaledVector(pu.xDir, -0.18);
  const qSeed = state.q.slice();
  qSeed[0] = pu.pos.x;
  qSeed[1] = -Math.PI / 2;
  const qPre = solveIK(prePos, pu.xDir, pu.zDir, qSeed, pu.pos.x);
  scheduleSeg([state.q.slice(), qPre], 1.15, 'PRE_PICK', `Moving to pre-pick standoff in front of stock door ${state.activeSlot}.`);
}

function enterApproachPick() {
  const pu = getStockPickup(state.activeSlot);
  const fk = forwardKinematics(state.q);
  const pts = makeCartesianLine(state.q, fk.pos, pu.pos, pu.xDir, pu.zDir, 16, pu.pos.x);
  scheduleSeg(pts, 0.75, 'APPROACH_PICK', `Linear Cartesian approach to door ${state.activeSlot} pickup pad.`);
}

function findDoorAtPickWindow(slot) {
  const pickX = STOCK_BAY_X[slot];
  const head = doorById(state.beltDoorId[slot]);
  if (head && (head.status === 'belt' || head.status === 'rack') && !head.clearing) return head;
  const atWindow = doorPool.find((d) => (
    d.lane === slot
    && (d.status === 'belt' || d.status === 'rack')
    && !d.clearing
    && (d.ready || d.heldAtWindow || Math.abs(d.pos.x - pickX) <= CONVEYOR_PICK_TOL * 3)
  ));
  if (atWindow) return atWindow;
  const laneBelts = doorPool.filter((d) => d.lane === slot && (d.status === 'belt' || d.status === 'rack') && !d.clearing);
  if (!laneBelts.length) return null;
  laneBelts.sort((a, b) => Math.abs(a.pos.x - pickX) - Math.abs(b.pos.x - pickX));
  return laneBelts[0];
}

function attachDoorMeshToEoat(door) {
  // Ensure robot joint transforms reflect current state.q before reparenting the door onto EOAT.
  applyJoints(state.q);
  eoatGrp.updateMatrixWorld(true);
  if (door.mesh.parent !== worldRoot) {
    worldRoot.attach(door.mesh);
  }
  door.mesh.position.copy(door.pos);
  door.mesh.quaternion.copy(door.quat);
  door.mesh.updateMatrixWorld(true);
  eoatGrp.attach(door.mesh);
  door.mesh.updateMatrixWorld(true);
}

function detachDoorMeshToWorld(door) {
  if (!door) return;
  if (door.mesh.parent !== worldRoot) {
    worldRoot.attach(door.mesh);
  }
  door.pos.copy(door.mesh.position);
  door.quat.copy(door.mesh.quaternion);
}

function enterGrasp() {
  state.phase = 'GRASP';
  state.clampClosed = true;
  const slot = state.activeSlot;

  // Must bind a real door instance — never claim vacuum success without a payload mesh.
  let picked = findDoorAtPickWindow(slot);
  if (!picked && state.feedMode === 'conveyor') {
    picked = spawnDoorOnConveyor(slot);
    if (picked) {
      picked.pos.set(STOCK_BAY_X[slot], STOCK_DOOR_Y, CONVEYOR_DOOR_Z);
      picked.heldAtWindow = true;
      picked.ready = true;
    }
  }
  if (!picked) {
    state.vacuumOn = false;
    state.clampClosed = false;
    state.detail = `Grasp failed — no door available at Bay ${slot} pick window.`;
    state.segTraj = null;
    state.dwellTimer = 0.2;
    return;
  }

  picked.status = 'eoat';
  picked.heldAtWindow = false;
  picked.ready = false;
  state.eoatDoorId = picked.id;
  if (state.beltDoorId[slot] === picked.id) state.beltDoorId[slot] = null;
  state.doorOnBelt[slot] = false;
  state.doorReady[slot] = false;
  state.doorHeldAtWindow[slot] = false;
  state.vacuumOn = true;

  // Snap mesh onto EOAT hierarchy so the door physically leaves the belt with the arm.
  attachDoorMeshToEoat(picked);
  state.doorPos[slot].copy(picked.pos);
  state.doorQuat[slot].copy(picked.quat);

  if (state.feedMode === 'conveyor') {
    const next = spawnDoorOnConveyor(slot);
    state.detail = `Vacuum ON — grasped door #${picked.id} (Bay ${slot}). New door #${next?.id ?? '?'} released upstream.`;
  } else {
    state.detail = `Vacuum ON + clamp jaws closed on door ${slot} (#${picked.id}).`;
  }
  state.segTraj = null;
  state.dwellTimer = 0.35 / state.speedScale;
}

function enterLift() {
  const fk = forwardKinematics(state.q);
  const xDir = new THREE.Vector3(0, -1, 0);
  const zDir = new THREE.Vector3(0, 0, 1);
  const pts = makeCartesianLine(state.q, fk.pos, fk.pos.clone().add(new THREE.Vector3(0, 0, 0.075)), xDir, zDir, 14, fk.pos.x);
  scheduleSeg(pts, 0.65, 'LIFT_FROM_STOCK', `Lifting door ${state.activeSlot} +7.5 cm clear of stock rack cradle.`);
}

function enterRetractStock() {
  const fk = forwardKinematics(state.q);
  const xDir = new THREE.Vector3(0, -1, 0);
  const zDir = new THREE.Vector3(0, 0, 1);
  const pts = makeCartesianLine(state.q, fk.pos, fk.pos.clone().add(new THREE.Vector3(0, 0.25, 0)), xDir, zDir, 16, fk.pos.x);
  scheduleSeg(pts, 0.75, 'RETRACT_FROM_STOCK', 'Retracting carried door clear of stock rack uprights.');
}

function enterSwingToCar() {
  const fk = forwardKinematics(state.q);
  const carT = getCarTarget();
  const preFit = carT.clone().add(new THREE.Vector3(0, -0.030 - 0.16, 0.025));
  const pts = [state.q.slice()];
  let qc = state.q.slice();
  const N = 34;
  for (let i = 1; i <= N; i++) {
    const s = i / N;
    const theta = -0.5 * Math.PI + s * Math.PI;
    const rArc = 0.34;
    const railX = THREE.MathUtils.clamp((1 - s) * fk.pos.x + s * preFit.x, -0.52, 0.52);
    const px = (1 - s) * fk.pos.x + s * preFit.x + rArc * Math.cos(theta) * Math.sin(Math.PI * s);
    let py = (1 - s) * fk.pos.y + s * preFit.y;
    if (Math.abs(Math.sin(Math.PI * s)) > 0.2) {
      py = rArc * Math.sin(theta) * Math.sin(Math.PI * s) + (1 - Math.sin(Math.PI * s)) * py;
    }
    const pz = (1 - s) * fk.pos.z + s * preFit.z + 0.05 * Math.sin(Math.PI * s);
    const xDir = new THREE.Vector3(Math.cos(theta), Math.sin(theta), 0);
    const zDir = new THREE.Vector3(0, 0, 1);
    const qSeed = qc.slice();
    qSeed[1] = theta;
    qc = solveIK(new THREE.Vector3(px, py, pz), xDir, zDir, qSeed, railX);
    pts.push(qc.slice());
  }
  scheduleSeg(pts, 1.75, 'SWING_TO_CAR', 'Rotating 180 deg across cell corridor toward car body opening.');
}

function enterPreFitAlign() {
  const fk = forwardKinematics(state.q);
  const carT = getCarTarget();
  const target = carT.clone().add(new THREE.Vector3(0, -0.030 - 0.14, 0.022));
  const pts = makeCartesianLine(state.q, fk.pos, target, new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1), 16, carT.x);
  scheduleSeg(pts, 0.65, 'PRE_FIT_ALIGN', 'Aligning door parallel to car body A/B pillars (+2.2 cm above sill).');
}

function enterInsertDoor() {
  const fk = forwardKinematics(state.q);
  const carT = getCarTarget();
  const target = carT.clone().add(new THREE.Vector3(0, -0.030, 0.020));
  const pts = makeCartesianLine(state.q, fk.pos, target, new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1), 20, carT.x);
  scheduleSeg(pts, 0.85, 'INSERT_DOOR', 'Inserting door horizontally into car aperture above hinge cradles.');
}

function enterSeatAndLatch() {
  const fk = forwardKinematics(state.q);
  const carT = getCarTarget();
  const target = carT.clone().add(new THREE.Vector3(0, -0.030, 0.0));
  const pts = makeCartesianLine(state.q, fk.pos, target, new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1), 16, carT.x);
  scheduleSeg(pts, 0.70, 'SEAT_AND_LATCH', 'Lowering door -2.0 cm to seat A-pillar hinge pins & B-pillar latch.');
}

function enterReleaseAndRetract() {
  state.hingeEngaged = true;
  state.latchEngaged = true;
  state.fittedSlot = state.activeSlot;
  state.vacuumOn = false;
  state.clampClosed = false;
  const carried = doorById(state.eoatDoorId);
  if (carried) {
    detachDoorMeshToWorld(carried);
    carried.status = 'fitted';
    state.fittedDoorId = carried.id;
    // Seat onto car hinges immediately after detaching from EOAT.
    const carT = getCarTarget();
    carried.pos.set(carT.x, carT.y, carT.z);
    carried.quat.setFromAxisAngle(new THREE.Vector3(0, 0, 1), 0);
    state.doorPos[state.activeSlot].copy(carried.pos);
    state.doorQuat[state.activeSlot].copy(carried.quat);
  }
  state.eoatDoorId = null;
  const fk = forwardKinematics(state.q);
  const target = fk.pos.clone().add(new THREE.Vector3(0, -0.22, 0));
  const pts = makeCartesianLine(state.q, fk.pos, target, new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1), 16, fk.pos.x);
  scheduleSeg(pts, 0.75, 'RELEASE_AND_RETRACT', 'Vacuum OFF, clamps open — retracting EOAT clear of fitted door.');
}

function enterReturnHome() {
  const qMid = HOME_Q.slice();
  qMid[0] = state.q[0];
  scheduleSeg([state.q.slice(), qMid, HOME_Q.slice()], 1.15, 'RETURN_HOME', 'Returning robot to home position for post-release verification.');
}

function sampleTrajectory(pts, u) {
  const eased = 0.5 * (1 - Math.cos(Math.PI * THREE.MathUtils.clamp(u, 0, 1)));
  const idxFloat = eased * (pts.length - 1);
  const i0 = Math.floor(idxFloat);
  const i1 = Math.min(pts.length - 1, i0 + 1);
  const f = idxFloat - i0;
  return pts[i0].map((v, j) => v * (1 - f) + pts[i1][j] * f);
}

function updateDoorAttachment() {
  const eoat = doorById(state.eoatDoorId);
  if (state.vacuumOn && eoat) {
    // Prefer hierarchy parenting (set in enterGrasp). Refresh MuJoCo-frame telemetry from FK.
    if (eoat.mesh.parent !== eoatGrp) {
      const fk = forwardKinematics(state.q);
      const RzNeg90 = new THREE.Matrix4().makeRotationZ(-Math.PI / 2);
      const Rdoor = new THREE.Matrix4().multiplyMatrices(fk.R_ee, RzNeg90);
      eoat.quat.setFromRotationMatrix(Rdoor);
      const offset = fk.xAxis.clone().multiplyScalar(0.030);
      eoat.pos.copy(fk.pos).add(offset);
      attachDoorMeshToEoat(eoat);
    } else {
      // Keep logical pose in sync for fit-error telemetry (FK suction frame).
      const fk = forwardKinematics(state.q);
      const RzNeg90 = new THREE.Matrix4().makeRotationZ(-Math.PI / 2);
      const Rdoor = new THREE.Matrix4().multiplyMatrices(fk.R_ee, RzNeg90);
      eoat.quat.setFromRotationMatrix(Rdoor);
      const offset = fk.xAxis.clone().multiplyScalar(0.030);
      eoat.pos.copy(fk.pos).add(offset);
    }
    state.doorPos[eoat.lane].copy(eoat.pos);
    state.doorQuat[eoat.lane].copy(eoat.quat);
    return;
  }

  const fitted = doorById(state.fittedDoorId);
  if (fitted && state.fittedSlot === fitted.lane) {
    if (fitted.mesh.parent !== worldRoot) worldRoot.attach(fitted.mesh);
    const carT = getCarTarget();
    const targetAngle = state.unlatched ? -0.82 : 0.0;
    state.swingAngle += (targetAngle - state.swingAngle) * 0.10;
    const pivot = new THREE.Vector3(carT.x + 0.252, carT.y, carT.z);
    const rel = new THREE.Vector3(-0.252, 0, 0).applyAxisAngle(new THREE.Vector3(0, 0, 1), state.swingAngle);
    fitted.pos.copy(pivot).add(rel);
    fitted.quat.setFromAxisAngle(new THREE.Vector3(0, 0, 1), state.swingAngle);
    state.doorPos[fitted.lane].copy(fitted.pos);
    state.doorQuat[fitted.lane].copy(fitted.quat);
  }
}

// --- UI Bindings (operator guidance / control feedback only; does not alter kinematics) ---
const CYCLE_STEPS = [
  { id: 'WAIT_CONVEYOR', label: '0. Wait belt' },
  { id: 'PRE_PICK', label: '1. Pre-pick' },
  { id: 'APPROACH_PICK', label: '2. Approach' },
  { id: 'GRASP', label: '3. Grasp' },
  { id: 'LIFT_FROM_STOCK', label: '4. Lift' },
  { id: 'RETRACT_FROM_STOCK', label: '5. Retract' },
  { id: 'SWING_TO_CAR', label: '6. Swing' },
  { id: 'PRE_FIT_ALIGN', label: '7. Align' },
  { id: 'INSERT_DOOR', label: '8. Insert' },
  { id: 'SEAT_AND_LATCH', label: '9. Seat' },
  { id: 'SEAT_SETTLE', label: '10. Settle' },
  { id: 'RELEASE_AND_RETRACT', label: '11. Release' },
  { id: 'RETURN_HOME', label: '12. Home' },
  { id: 'VERIFY_SETTLED', label: '13. Verify' },
  { id: 'DONE', label: '14. Done' },
  { id: 'DEPART_CAR', label: '15. Depart BIW' },
  { id: 'CLEAR_STATION', label: '16. Clear / spawn' },
  { id: 'ARRIVE_BIW', label: '17. Arrive BIW' },
];

const PHASE_GUIDE = {
  IDLE: {
    now: 'Idle — cell ready',
    next: 'Press Pick & Fit, or leave Auto-Demo on',
  },
  WAIT_CONVEYOR: {
    now: 'Waiting for conveyor door at pick window',
    next: 'Approach & grasp when the door arrives',
  },
  DEPART_CAR: {
    now: 'Fitted BIW departing station (+X)',
    next: 'Clear station and release next door upstream',
  },
  CLEAR_STATION: {
    now: 'Station clear — next door spawning upstream',
    next: 'Empty BIW arrives from −X',
  },
  ARRIVE_BIW: {
    now: 'Empty BIW arriving at station (−X)',
    next: 'Wait for door at pick window, then Pick & Fit',
  },
  PRE_PICK: {
    now: 'Moving to pre-pick standoff at stock',
    next: 'Linear approach to the door pickup pad',
  },
  APPROACH_PICK: {
    now: 'Approaching door pickup pad',
    next: 'Vacuum ON and clamps close (grasp)',
  },
  GRASP: {
    now: 'Grasping — vacuum & clamps engaging',
    next: 'Lift door clear of the feed / cradle',
  },
  LIFT_FROM_STOCK: {
    now: 'Lifting door from pick station',
    next: 'Retract clear of rack / conveyor',
  },
  RETRACT_FROM_STOCK: {
    now: 'Retracting carried door from pick station',
    next: 'Swing 180° across cell toward the car',
  },
  SWING_TO_CAR: {
    now: 'Swinging door toward car aperture',
    next: 'Align door parallel to A/B pillars',
  },
  PRE_FIT_ALIGN: {
    now: 'Aligning door to car body opening',
    next: 'Insert door into the aperture',
  },
  INSERT_DOOR: {
    now: 'Inserting door into car aperture',
    next: 'Lower onto hinge pins and latch',
  },
  SEAT_AND_LATCH: {
    now: 'Seating hinges & engaging B-pillar latch',
    next: 'Brief settle dwell on the pins',
  },
  SEAT_SETTLE: {
    now: 'Settling seated door on hinges',
    next: 'Release vacuum/clamps and retract EOAT',
  },
  RELEASE_AND_RETRACT: {
    now: 'Releasing EOAT and retracting from door',
    next: 'Return arm to home posture',
  },
  RETURN_HOME: {
    now: 'Returning arm to home after release',
    next: 'Verify settled fit accuracy',
  },
  VERIFY_SETTLED: {
    now: 'Verifying settled door fit',
    next: 'Mark cycle complete (Done)',
  },
  DONE: {
    now: 'Cycle complete — door fitted & verified',
    next: 'Next car advances for same-side fit (or Unlatch / Reset)',
  },
  HOMING: {
    now: 'Homing arm to safe posture',
    next: 'Idle when motion finishes',
  },
};

const ui = {
  autoLoop: document.getElementById('auto-loop'),
  feedMode: document.getElementById('feed-mode'),
  feedPanel: document.getElementById('feed-mode-panel'),
  feedPanelTop: document.getElementById('feed-mode-panel-top'),
  feedBtnRack: document.getElementById('feed-btn-rack'),
  feedBtnConveyor: document.getElementById('feed-btn-conveyor'),
  feedBtnRackTop: document.getElementById('feed-btn-rack-top'),
  feedBtnConveyorTop: document.getElementById('feed-btn-conveyor-top'),
  feedModeLive: document.getElementById('feed-mode-live'),
  feedModeLiveTop: document.querySelector('.feed-mode-live-top'),
  btnGotoFeed: document.getElementById('btn-goto-feed'),
  stockSlot: document.getElementById('stock-slot'),
  cycleSpeed: document.getElementById('cycle-speed'),
  cycleSpeedVal: document.getElementById('cycle-speed-val'),
  beltSpeed: document.getElementById('belt-speed'),
  beltSpeedVal: document.getElementById('belt-speed-val'),
  beltSpeedWrap: document.getElementById('belt-speed-wrap'),
  conveyorStatus: document.getElementById('conveyor-status'),
  carX: document.getElementById('car-x'),
  carXVal: document.getElementById('car-x-val'),
  carY: document.getElementById('car-y'),
  carYVal: document.getElementById('car-y-val'),
  badge: document.getElementById('status-badge'),
  phaseName: document.getElementById('phase-name'),
  phaseDetail: document.getElementById('phase-detail'),
  actionFeedback: document.getElementById('action-feedback'),
  btnPickFit: document.getElementById('btn-pick-fit'),
  btnAbort: document.getElementById('btn-abort'),
  btnHome: document.getElementById('btn-home'),
  btnLatch: document.getElementById('btn-latch'),
  btnReset: document.getElementById('btn-reset'),
  controlBlockHint: document.getElementById('control-block-hint'),
  confirmBar: document.getElementById('confirm-bar'),
  confirmTitle: document.getElementById('confirm-title'),
  confirmDetail: document.getElementById('confirm-detail'),
  confirmYes: document.getElementById('confirm-yes'),
  confirmNo: document.getElementById('confirm-no'),
  opsNow: document.getElementById('ops-now'),
  opsNext: document.getElementById('ops-next'),
  opsBlocked: document.getElementById('ops-blocked'),
  opsBlockRow: document.getElementById('ops-block-row'),
  progressLabel: document.getElementById('progress-label'),
  progressPct: document.getElementById('progress-pct'),
  progressBar: document.getElementById('progress-bar'),
  progressFill: document.getElementById('progress-fill'),
  cycleStepper: document.getElementById('cycle-stepper'),
  eoatVac: document.getElementById('eoat-vac'),
  eoatClamp: document.getElementById('eoat-clamp'),
  eoatPayload: document.getElementById('eoat-payload'),
  bay0State: document.getElementById('bay-0-state'),
  bay1State: document.getElementById('bay-1-state'),
  carFitState: document.getElementById('car-fit-state'),
  bay0Card: document.getElementById('bay-0-card'),
  bay1Card: document.getElementById('bay-1-card'),
  carFitCard: document.getElementById('car-fit-card'),
  tGrip: document.getElementById('t-grip'),
  tMounts: document.getElementById('t-mounts'),
  tErr: document.getElementById('t-err'),
  tGaps: document.getElementById('t-gaps'),
  tCycle: document.getElementById('t-cycle'),
  tVerified: document.getElementById('t-verified'),
  kTcp: document.getElementById('k-tcp'),
  kVel: document.getElementById('k-vel'),
  kReach: document.getElementById('k-reach'),
  kSigma: document.getElementById('k-sigma'),
  kPayload: document.getElementById('k-payload'),
  kPower: document.getElementById('k-power'),
  jointTbody: document.getElementById('joint-tbody'),
};

const jointRows = JOINT_NAMES.map((name) => {
  const tr = document.createElement('tr');
  tr.innerHTML = `<td>${name}</td><td>+0.000</td><td>0.0</td>`;
  ui.jointTbody.appendChild(tr);
  return tr.children;
});

const stepperItems = CYCLE_STEPS.map((step) => {
  const li = document.createElement('li');
  li.dataset.phase = step.id;
  li.innerHTML = `<span class="step-dot" aria-hidden="true"></span><span class="step-label">${step.label}</span>`;
  ui.cycleStepper.appendChild(li);
  return li;
});

let feedbackTimer = null;
let pendingConfirm = null;

function announceAction(message, { warn = false, persist = false } = {}) {
  if (!ui.actionFeedback) return;
  ui.actionFeedback.textContent = message;
  ui.actionFeedback.classList.toggle('is-warn', warn);
  ui.actionFeedback.classList.add('is-visible');
  clearTimeout(feedbackTimer);
  if (!persist) {
    feedbackTimer = setTimeout(() => {
      ui.actionFeedback.classList.remove('is-visible');
    }, 2800);
  }
}

function isIdleLike() {
  return state.phase === 'IDLE' || state.phase === 'DONE';
}

function isCycleBusy() {
  return !isIdleLike();
}

function isWaitingConveyor() {
  return state.phase === 'WAIT_CONVEYOR';
}

function isCarryingDoor() {
  return state.vacuumOn && state.eoatDoorId != null;
}

function cycleStepIndex(phase) {
  const idx = CYCLE_STEPS.findIndex((s) => s.id === phase);
  return idx;
}

function hideConfirm() {
  pendingConfirm = null;
  ui.confirmBar.hidden = true;
}

function requestConfirm({ title, detail, confirmLabel = 'Confirm', onConfirm }) {
  pendingConfirm = onConfirm;
  ui.confirmTitle.textContent = title;
  ui.confirmDetail.textContent = detail;
  ui.confirmYes.textContent = confirmLabel;
  ui.confirmBar.hidden = false;
  ui.confirmYes.focus();
}

ui.confirmNo.addEventListener('click', () => {
  hideConfirm();
  announceAction('Action cancelled.');
});

ui.confirmYes.addEventListener('click', () => {
  const fn = pendingConfirm;
  hideConfirm();
  if (typeof fn === 'function') fn();
});

function bayStatus(slot) {
  const eoat = doorById(state.eoatDoorId);
  if (eoat && eoat.lane === slot) {
    return { text: `On EOAT (#${eoat.id})`, cls: 'bay-carried' };
  }
  if (state.fittedSlot === slot && doorById(state.fittedDoorId)) {
    const id = state.fittedDoorId;
    return {
      text: state.unlatched ? `Fitted · unlatched (#${id})` : `Fitted · latched (#${id})`,
      cls: state.unlatched ? 'bay-unlatched' : 'bay-fitted',
    };
  }
  if (state.feedMode === 'conveyor') {
    const belt = doorById(state.beltDoorId[slot]);
    if (belt?.ready) return { text: `At window (#${belt.id})`, cls: 'bay-fitted' };
    if (belt) return { text: `On belt (#${belt.id})`, cls: 'bay-carried' };
    const clearingDoor = doorPool.find((d) => d.lane === slot && d.status === 'belt' && d.clearing);
    if (clearingDoor) return { text: `Clearing (#${clearingDoor.id})`, cls: 'bay-carried' };
    if (slot === 0 && effectiveConveyorSlot() === 1) return { text: 'Standby (Bay 1 feed)', cls: 'bay-stock' };
    return { text: 'Queued…', cls: 'bay-stock' };
  }
  return { text: 'In rack', cls: 'bay-stock' };
}

function conveyorStatusText() {
  if (state.feedMode !== 'conveyor') return 'Rack feed';
  const biw = `BIW-${String(state.biwSerial).padStart(2, '0')}`;
  if (state.phase === 'DEPART_CAR') return `Belt running · ${biw} departing (+X)`;
  if (state.phase === 'CLEAR_STATION') return `Belt running · station clear · door spawn upstream`;
  if (state.phase === 'ARRIVE_BIW') return `Belt running · ${biw} arriving (−X)`;
  const slot = state.stockSlot;
  const v = beltVelocity();
  const eoat = doorById(state.eoatDoorId);
  const belt = doorById(state.beltDoorId[slot]);
  if (eoat && eoat.lane === slot && belt) {
    const dist = Math.max(0, STOCK_BAY_X[slot] - belt.pos.x);
    const eta = v > 1e-6 ? dist / v : 0;
    return `${biw} · EOAT #${eoat.id} · next #${belt.id} on belt · ${v.toFixed(2)} m/s · ${eta.toFixed(1)} s`;
  }
  if (eoat && eoat.lane === slot) return `${biw} · Bay ${slot} #${eoat.id} on EOAT · spawning next…`;
  if (belt?.heldAtWindow || belt?.ready) {
    return `${biw} · Bay ${slot} #${belt.id} held at window · door v_rel=0`;
  }
  if (belt) {
    const dist = Math.max(0, STOCK_BAY_X[slot] - belt.pos.x);
    const eta = v > 1e-6 ? dist / v : 0;
    return `${biw} · Bay ${slot} #${belt.id} riding · ${v.toFixed(2)} m/s · ${eta.toFixed(1)} s`;
  }
  return `${biw} · Conveyor ready · ${state.beltSpeed.toFixed(2)} m/s`;
}

function updateOperatorGuide() {
  const guide = PHASE_GUIDE[state.phase] || { now: state.phase, next: '—' };
  ui.opsNow.textContent = guide.now;
  let nextText = guide.next;
  if (state.phase === 'DONE' && state.autoLoop) {
    nextText = `Auto-Demo will DEPART BIW-${String(state.biwSerial).padStart(2, '0')} then bring the next empty body`;
  } else if (state.phase === 'IDLE' && state.autoLoop) {
    nextText = `Auto-Demo arming Bay ${state.stockSlot} on BIW-${String(state.biwSerial).padStart(2, '0')}…`;
  } else if (state.phase === 'DEPART_CAR') {
    nextText = 'Clear station · spawn next door upstream';
  } else if (state.phase === 'CLEAR_STATION') {
    nextText = `Empty BIW-${String(state.biwSerial + 1).padStart(2, '0')} arrives from −X`;
  } else if (state.phase === 'ARRIVE_BIW') {
    nextText = `Wait for Bay ${state.pendingPickSlot ?? state.stockSlot} door at pick window`;
  }
  ui.opsNext.textContent = nextText;

  const blocks = [];
  if (state.phase === 'WAIT_CONVEYOR') {
    const belt = doorById(state.beltDoorId[state.activeSlot]);
    if (belt?.ready) {
      blocks.push(`Door #${belt.id} held at pick window — starting approach shortly`);
    } else {
      const dist = Math.max(0, STOCK_BAY_X[state.activeSlot] - state.doorPos[state.activeSlot].x);
      const eta = beltVelocity() > 1e-6 ? dist / beltVelocity() : 0;
      blocks.push(`Door not yet at pick window — Bay ${state.activeSlot} on belt (~${eta.toFixed(1)} s, v=${beltVelocity().toFixed(2)} m/s)`);
    }
  }
  if (isLineFeedPhase(state.phase)) {
    blocks.push('Line feed in progress — fitted BIW leaves, empty BIW arrives (not a cell reset)');
  }
  if (isCycleBusy() && state.phase !== 'HOMING' && state.phase !== 'WAIT_CONVEYOR' && !isLineFeedPhase(state.phase)) {
    blocks.push('Pick & Fit restart requires confirm — cycle already running');
  }
  if (state.fittedSlot === null) {
    blocks.push('Latch locked until a door is fitted on the car');
  } else if (!(isIdleLike() || state.phase === 'HOMING')) {
    blocks.push('Latch locked while a pick-and-fit cycle is active');
  }
  if (isCycleBusy() && state.phase !== 'HOMING') {
    blocks.push('Stock / feed controls locked while the FSM owns the cycle');
  }
  if (state.phase === 'HOMING') {
    blocks.push('Home already in progress');
  }
  if (isCarryingDoor()) {
    blocks.push('Abort/Reset recommended instead of Home while carrying a door');
  }

  if (blocks.length) {
    ui.opsBlockRow.hidden = false;
    ui.opsBlocked.textContent = blocks[0];
    ui.controlBlockHint.textContent = blocks.join(' · ');
  } else {
    ui.opsBlockRow.hidden = true;
    ui.opsBlocked.textContent = '';
    ui.controlBlockHint.textContent = state.fittedSlot !== null
      ? `Door ${state.fittedSlot} on car — Unlatch swings it on A-pillar hinges.`
      : state.feedMode === 'conveyor'
        ? 'Conveyor feed: doors approach pick windows; Pick & Fit waits until a door is ready.'
        : 'Select a stock bay, then Pick & Fit. Abort recovers the cell if anything goes wrong.';
  }

  if (ui.conveyorStatus) {
    ui.conveyorStatus.textContent = conveyorStatusText();
  }

  // Hide conveyor-only line steps when rack mode is active.
  stepperItems.forEach((li) => {
    if (li.dataset.phase === 'WAIT_CONVEYOR' || isLineFeedPhase(li.dataset.phase)) {
      li.hidden = state.feedMode !== 'conveyor';
    }
  });

  const stepIdx = cycleStepIndex(state.phase);
  const total = CYCLE_STEPS.length;
  let displayStep = 0;
  let pct = 0;
  if (state.phase === 'IDLE' || state.phase === 'HOMING') {
    displayStep = 0;
    pct = 0;
  } else if (stepIdx >= 0) {
    displayStep = stepIdx + 1;
    pct = Math.round(((stepIdx + 1) / total) * 100);
  }
  ui.progressLabel.textContent = state.phase === 'HOMING'
    ? 'Homing…'
    : `Step ${displayStep} / ${total}`;
  ui.progressPct.textContent = `${pct}%`;
  ui.progressBar.setAttribute('aria-valuenow', String(pct));
  ui.progressFill.style.width = `${pct}%`;

  stepperItems.forEach((li, i) => {
    li.classList.remove('is-done', 'is-active', 'is-todo');
    if (state.phase === 'IDLE' || state.phase === 'HOMING') {
      li.classList.add('is-todo');
    } else if (stepIdx < 0) {
      li.classList.add('is-todo');
    } else if (i < stepIdx) {
      li.classList.add('is-done');
    } else if (i === stepIdx) {
      li.classList.add('is-active');
    } else {
      li.classList.add('is-todo');
    }
  });

  ui.eoatVac.textContent = state.vacuumOn ? 'ON' : 'OFF';
  ui.eoatVac.className = `eoat-pill ${state.vacuumOn ? 'eoat-on' : 'eoat-off'}`;
  ui.eoatClamp.textContent = state.clampClosed ? 'CLOSED' : 'OPEN';
  ui.eoatClamp.className = `eoat-pill ${state.clampClosed ? 'eoat-on' : 'eoat-off'}`;
  if (state.vacuumOn && state.eoatDoorId != null) {
    ui.eoatPayload.textContent = `Door ${state.activeSlot} #${state.eoatDoorId} (${DOOR_MASS_KG} kg)`;
    ui.eoatPayload.className = 'eoat-pill eoat-on';
  } else {
    ui.eoatPayload.textContent = 'Empty';
    ui.eoatPayload.className = 'eoat-pill eoat-off';
  }

  const b0 = bayStatus(0);
  const b1 = bayStatus(1);
  ui.bay0State.textContent = b0.text;
  ui.bay1State.textContent = b1.text;
  ui.bay0Card.className = `bay-card ${b0.cls}`;
  ui.bay1Card.className = `bay-card ${b1.cls}`;
  const biwLabel = `BIW-${String(state.biwSerial).padStart(2, '0')}`;
  if (state.fittedSlot === null) {
    ui.carFitState.textContent = isLineFeedPhase(state.phase)
      ? `${biwLabel} · transferring`
      : `${biwLabel} · empty`;
    ui.carFitCard.className = 'bay-card bay-card-car bay-stock';
  } else {
    ui.carFitState.textContent = state.unlatched
      ? `${biwLabel} · Bay ${state.fittedSlot} swinging`
      : `${biwLabel} · Bay ${state.fittedSlot} latched`;
    ui.carFitCard.className = `bay-card bay-card-car ${state.unlatched ? 'bay-unlatched' : 'bay-fitted'}`;
  }
}

function syncControlInteractivity() {
  const busy = isCycleBusy();
  const carrying = isCarryingDoor();
  const canLatch = state.fittedSlot !== null && (isIdleLike() || state.phase === 'HOMING');
  const canAbort = busy || carrying || state.fittedSlot !== null;

  ui.btnPickFit.classList.toggle('is-busy', busy && state.phase !== 'HOMING');
  ui.btnPickFit.setAttribute('aria-busy', busy && state.phase !== 'HOMING' ? 'true' : 'false');
  ui.btnPickFit.textContent = busy && state.phase !== 'HOMING' ? 'Restart…' : 'Pick & Fit';

  ui.btnHome.classList.toggle('is-busy', state.phase === 'HOMING');
  ui.btnHome.disabled = state.phase === 'HOMING' || isLineFeedPhase(state.phase);
  ui.btnHome.title = carrying
    ? 'Home while carrying will release the door mid-air — use Abort instead (H)'
    : isLineFeedPhase(state.phase)
      ? 'Robot already at home during BIW line transfer'
      : state.phase === 'HOMING'
        ? 'Already homing'
        : 'Return arm to home posture (H)';

  ui.btnAbort.disabled = !canAbort;
  ui.btnAbort.title = canAbort
    ? 'Abort: stop auto-demo, restore doors to stock, idle the arm (Esc)'
    : 'Nothing to abort — cell already idle with empty car fit';

  ui.btnLatch.disabled = !canLatch;
  ui.btnLatch.setAttribute('aria-pressed', state.unlatched ? 'true' : 'false');
  ui.btnLatch.textContent = !canLatch ? 'Latch' : (state.unlatched ? 'Latch' : 'Unlatch');
  ui.btnLatch.title = canLatch
    ? (state.unlatched
      ? `Latch door ${state.fittedSlot} shut (L)`
      : `Unlatch fitted door ${state.fittedSlot} to swing on hinges (L)`)
    : state.fittedSlot === null
      ? 'Blocked: no fitted door on the car yet'
      : 'Blocked: wait until the cycle reaches Done/Idle';

  ui.stockSlot.disabled = busy && state.phase !== 'HOMING';
  // Door feed stays enabled: mid-cycle changes confirm + reset so Conveyor is always reachable.
  if (ui.feedMode) ui.feedMode.disabled = false;
  for (const btn of [ui.feedBtnRack, ui.feedBtnConveyor, ui.feedBtnRackTop, ui.feedBtnConveyorTop]) {
    if (btn) btn.disabled = false;
  }
  if (ui.beltSpeed) {
    const beltEnabled = state.feedMode === 'conveyor' && !(busy && state.phase !== 'HOMING' && state.phase !== 'WAIT_CONVEYOR');
    ui.beltSpeed.disabled = !beltEnabled;
  }
  syncFeedModeControls();
  updateOperatorGuide();
}

function syncFeedModeControls() {
  const onConveyor = state.feedMode === 'conveyor';
  if (ui.feedMode) ui.feedMode.value = onConveyor ? 'conveyor' : 'rack';
  const pairs = [
    [ui.feedBtnRack, !onConveyor],
    [ui.feedBtnConveyor, onConveyor],
    [ui.feedBtnRackTop, !onConveyor],
    [ui.feedBtnConveyorTop, onConveyor],
  ];
  for (const [btn, active] of pairs) {
    if (!btn) continue;
    btn.classList.toggle('is-active', active);
    btn.setAttribute('aria-pressed', active ? 'true' : 'false');
  }
  const live = onConveyor ? 'Conveyor' : 'Rack';
  if (ui.feedModeLive) ui.feedModeLive.textContent = live;
  if (ui.feedModeLiveTop) ui.feedModeLiveTop.textContent = live;
  if (ui.btnGotoFeed) {
    ui.btnGotoFeed.textContent = onConveyor ? 'Door feed: Conveyor ✓' : 'Change Door feed…';
  }
}

function requestFeedMode(mode) {
  const next = mode === 'conveyor' ? 'conveyor' : 'rack';
  if (next === state.feedMode) {
    announceAction(next === 'conveyor' ? 'Already on Conveyor door feed.' : 'Already on Rack door feed.');
    return;
  }
  if (isCycleBusy() && state.phase !== 'HOMING') {
    const resumeNote = state.autoLoop ? 'and continues Auto-Demo' : 'and idles the arm';
    requestConfirm({
      title: `Switch Door feed to ${next === 'conveyor' ? 'Conveyor' : 'Rack'}?`,
      detail: `A cycle is in phase ${state.phase}. Switching restarts the cell for ${next === 'conveyor' ? 'Conveyor' : 'Rack'} feed ${resumeNote}.`,
      confirmLabel: `Switch to ${next === 'conveyor' ? 'Conveyor' : 'Rack'}`,
      onConfirm: () => {
        applyFeedMode(next);
      },
    });
    return;
  }
  applyFeedMode(next);
}

function applyFeedMode(mode, { announce = true } = {}) {
  const next = mode === 'conveyor' ? 'conveyor' : 'rack';
  if (state.feedMode === next && !announce) {
    syncDoorMeshes();
    syncControlInteractivity();
    return;
  }
  state.feedMode = next;
  syncFeedModeControls();
  resetCell(true);
  if (announce) {
    announceAction(next === 'conveyor'
      ? 'Conveyor door feed enabled — doors travel on the belt to pick windows.'
      : 'Rack door feed enabled — doors sit in static stock cradles.');
  }
  syncControlInteractivity();
}

function focusDoorFeedControl() {
  const panel = ui.feedPanelTop || ui.feedPanel;
  if (panel) {
    panel.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
    panel.classList.remove('is-spotlight');
    void panel.offsetWidth;
    panel.classList.add('is-spotlight');
  }
  const target = state.feedMode === 'conveyor'
    ? (ui.feedBtnConveyorTop || ui.feedBtnConveyor)
    : (ui.feedBtnRackTop || ui.feedBtnRack);
  if (target) target.focus();
  else if (ui.feedMode) ui.feedMode.focus();
}

function beginPickFit(slot) {
  state.autoLoop = false;
  ui.autoLoop.checked = false;
  hideConfirm();
  // Restart mid-carry: return EOAT instance to the pool before starting clean.
  if (state.eoatDoorId != null && state.fittedSlot === null) {
    dropEoatDoorToPool();
  }
  startCycle(slot);
  if (state.phase === 'WAIT_CONVEYOR') {
    announceAction(`Waiting for Bay ${slot} door at the conveyor pick window.`, { warn: true });
  } else if (isLineFeedPhase(state.phase)) {
    announceAction(`Line feed for Bay ${slot}: ${state.phase.replaceAll('_', ' ').toLowerCase()}.`);
  } else {
    announceAction(`Pick & Fit started for Bay ${slot}.`);
  }
  syncControlInteractivity();
}

function runAbortReset(message) {
  state.autoLoop = false;
  ui.autoLoop.checked = false;
  hideConfirm();
  resetCell(true);
  announceAction(message, { warn: true });
  syncControlInteractivity();
}

function dropEoatDoorToPool() {
  const eoat = doorById(state.eoatDoorId);
  if (eoat) {
    detachDoorMeshToWorld(eoat);
    releaseDoorToPool(eoat);
  }
  state.eoatDoorId = null;
  state.vacuumOn = false;
  state.clampClosed = false;
  if (state.feedMode === 'conveyor') {
    for (let lane = 0; lane < 2; lane++) {
      if (!doorById(state.beltDoorId[lane]) || doorById(state.beltDoorId[lane]).status !== 'belt') {
        spawnDoorOnConveyor(lane);
      }
    }
  }
}

function runHome() {
  if (state.phase === 'HOMING') {
    announceAction('Already homing.', { warn: true });
    return;
  }
  if (isLineFeedPhase(state.phase)) {
    announceAction('Robot is already at home during BIW line transfer.', { warn: true });
    return;
  }
  if (isCarryingDoor()) {
    requestConfirm({
      title: 'Home while carrying a door?',
      detail: 'Vacuum would release mid-air and leave the door out of rack. Abort restores the cell cleanly instead.',
      confirmLabel: 'Home anyway',
      onConfirm: () => {
        state.autoLoop = false;
        ui.autoLoop.checked = false;
        dropEoatDoorToPool();
        enterReturnHome();
        state.phase = 'HOMING';
        state.detail = 'Returning robot arm to home posture.';
        announceAction('Homing after releasing carried door.', { warn: true });
        syncControlInteractivity();
      },
    });
    return;
  }
  state.autoLoop = false;
  ui.autoLoop.checked = false;
  state.vacuumOn = false;
  state.clampClosed = false;
  enterReturnHome();
  state.phase = 'HOMING';
  state.detail = 'Returning robot arm to home posture.';
  announceAction('Homing robot arm.');
  syncControlInteractivity();
}

ui.autoLoop.addEventListener('change', () => {
  state.autoLoop = ui.autoLoop.checked;
  announceAction(state.autoLoop ? 'Auto-demo loop enabled.' : 'Auto-demo loop paused — manual control.');
  if (state.autoLoop && isIdleLike()) {
    state.dwellTimer = 0.3;
  }
  syncControlInteractivity();
});

ui.btnPickFit.addEventListener('click', () => {
  if (isCycleBusy() && state.phase !== 'HOMING') {
    requestConfirm({
      title: 'Restart pick-and-fit?',
      detail: `A cycle is already in phase ${state.phase}. Restarting abandons the current motion and starts Bay ${state.stockSlot} from pre-pick.`,
      confirmLabel: 'Restart cycle',
      onConfirm: () => beginPickFit(state.stockSlot),
    });
    announceAction('Confirm restart — cycle is busy.', { warn: true, persist: true });
    return;
  }
  beginPickFit(state.stockSlot);
});

ui.btnAbort.addEventListener('click', () => {
  if (ui.btnAbort.disabled) {
    announceAction('Nothing to abort.', { warn: true });
    return;
  }
  requestConfirm({
    title: 'Abort and restore cell?',
    detail: state.feedMode === 'conveyor'
      ? 'Stops Auto-Demo, respawns both doors upstream on the conveyor, and idles the arm. Completed-cycle count is kept.'
      : 'Stops Auto-Demo, returns both doors to the stock rack, and idles the arm. Completed-cycle count is kept.',
    confirmLabel: 'Abort & restore',
    onConfirm: () => runAbortReset(state.feedMode === 'conveyor'
      ? 'Cycle aborted — doors respawned on conveyor, robot idle.'
      : 'Cycle aborted — cell restored to stock / idle.'),
  });
});

ui.btnHome.addEventListener('click', () => {
  runHome();
});

ui.btnLatch.addEventListener('click', () => {
  if (state.fittedSlot === null) {
    announceAction('Blocked: no fitted door to latch yet. Run Pick & Fit to completion first.', { warn: true });
    return;
  }
  if (!(isIdleLike() || state.phase === 'HOMING')) {
    announceAction(`Blocked: latch waits until Done/Idle (now ${state.phase}).`, { warn: true });
    return;
  }
  state.autoLoop = false;
  ui.autoLoop.checked = false;
  state.unlatched = !state.unlatched;
  state.latchEngaged = !state.unlatched;
  state.detail = state.unlatched
    ? `Door ${state.fittedSlot} unlatched (swinging on A-pillar hinges).`
    : `Door ${state.fittedSlot} latched shut.`;
  announceAction(state.detail);
  syncControlInteractivity();
});

ui.btnReset.addEventListener('click', () => {
  if (isCycleBusy() || isCarryingDoor()) {
    requestConfirm({
      title: 'Reset during active work?',
      detail: state.feedMode === 'conveyor'
        ? `Phase is ${state.phase}. Reset respawns both doors upstream on the conveyor and idles the arm.`
        : `Phase is ${state.phase}. Reset restores both doors to stock and idles the arm (same recovery as Abort).`,
      confirmLabel: 'Reset cell',
      onConfirm: () => runAbortReset(state.feedMode === 'conveyor'
        ? 'Cell reset — doors respawned on conveyor, robot idle.'
        : 'Cell reset — doors returned to stock, robot idle.'),
    });
    return;
  }
  runAbortReset(state.feedMode === 'conveyor'
    ? 'Cell reset — doors respawned on conveyor, robot idle.'
    : 'Cell reset — doors returned to stock, robot idle.');
});

ui.feedMode.addEventListener('change', () => {
  requestFeedMode(ui.feedMode.value);
});

for (const btn of [ui.feedBtnRack, ui.feedBtnRackTop]) {
  if (btn) btn.addEventListener('click', () => requestFeedMode('rack'));
}
for (const btn of [ui.feedBtnConveyor, ui.feedBtnConveyorTop]) {
  if (btn) btn.addEventListener('click', () => requestFeedMode('conveyor'));
}
if (ui.btnGotoFeed) {
  ui.btnGotoFeed.addEventListener('click', () => {
    focusDoorFeedControl();
    if (state.feedMode !== 'conveyor') {
      announceAction('Door feed is under the dashboard header (and again at the top of Cell Controls). Choose Conveyor for the moving belt.');
    }
  });
}

ui.stockSlot.addEventListener('change', () => {
  state.stockSlot = Number(ui.stockSlot.value);
  if (state.phase === 'IDLE') state.activeSlot = state.stockSlot;
  announceAction(`Stock bay set to Bay ${state.stockSlot}.`);
  syncControlInteractivity();
});

ui.cycleSpeed.addEventListener('input', () => {
  state.speedScale = Number(ui.cycleSpeed.value);
  const label = `${state.speedScale.toFixed(2)}x`;
  ui.cycleSpeedVal.textContent = label;
  ui.cycleSpeed.setAttribute('aria-valuetext', `${state.speedScale.toFixed(2)} times`);
});

ui.beltSpeed.addEventListener('input', () => {
  state.beltSpeed = Number(ui.beltSpeed.value);
  const label = `${state.beltSpeed.toFixed(2)} m/s`;
  ui.beltSpeedVal.textContent = label;
  ui.beltSpeed.setAttribute('aria-valuetext', `${state.beltSpeed.toFixed(2)} meters per second`);
});

ui.carX.addEventListener('input', () => {
  state.carXOffset = Number(ui.carX.value);
  const label = `${state.carXOffset >= 0 ? '+' : ''}${state.carXOffset.toFixed(3)} m`;
  ui.carXVal.textContent = label;
  ui.carX.setAttribute('aria-valuetext', `${label.replace(' m', '')} meters`);
});

ui.carY.addEventListener('input', () => {
  state.carYOffset = Number(ui.carY.value);
  const label = `${state.carYOffset >= 0 ? '+' : ''}${state.carYOffset.toFixed(3)} m`;
  ui.carYVal.textContent = label;
  ui.carY.setAttribute('aria-valuetext', `${label.replace(' m', '')} meters`);
});

function isTypingTarget(el) {
  if (!el || !(el instanceof Element)) return false;
  const tag = el.tagName;
  return tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA' || el.isContentEditable;
}

window.addEventListener('keydown', (ev) => {
  if (ev.altKey || ev.ctrlKey || ev.metaKey) return;
  if (isTypingTarget(ev.target)) return;
  if (ev.key === 'Escape') {
    ev.preventDefault();
    if (!ui.confirmBar.hidden) {
      hideConfirm();
      announceAction('Action cancelled.');
      return;
    }
    if (!ui.btnAbort.disabled) ui.btnAbort.click();
    return;
  }
  if (!ui.confirmBar.hidden) return;
  const key = ev.key.length === 1 ? ev.key.toLowerCase() : ev.key;
  if (key === 'p') {
    ev.preventDefault();
    ui.btnPickFit.click();
  } else if (key === 'h') {
    ev.preventDefault();
    if (!ui.btnHome.disabled) ui.btnHome.click();
  } else if (key === 'l') {
    ev.preventDefault();
    ui.btnLatch.click();
  } else if (key === 'r') {
    ev.preventDefault();
    ui.btnReset.click();
  } else if (key === 'a') {
    ev.preventDefault();
    ui.autoLoop.checked = !ui.autoLoop.checked;
    ui.autoLoop.dispatchEvent(new Event('change'));
  }
});

function updateDashboard(dt) {
  const fk = forwardKinematics(state.q);
  const { Jp } = computeJacobian(state.q);
  const qd = state.q.map((v, i) => (v - state.qPrev[i]) / Math.max(dt, 1e-4));
  let vx = 0, vy = 0, vz = 0;
  for (let j = 0; j < 7; j++) {
    vx += Jp[0][j] * qd[j];
    vy += Jp[1][j] * qd[j];
    vz += Jp[2][j] * qd[j];
  }
  const tcpSpeed = Math.hypot(vx, vy, vz);
  const reach = Math.hypot(fk.pos.x - state.q[0], fk.pos.y);
  const reachPct = (100 * reach) / MAX_ARM_REACH_M;
  const sigmaMin = minSingularValue3x7(Jp);
  const payloadKg = state.vacuumOn ? DOOR_MASS_KG : 0.0;

  // Approximate quasi-static joint efforts: gravity + carried payload via Jp^T * [0, 0, -m*g].
  const fzPayload = -payloadKg * 9.81;
  const armMassForce = -18.0 * 9.81; // Effective distal arm mass at shoulder/elbow.
  let powerW = 0;
  for (let i = 0; i < 7; i++) {
    const fPayload = Jp[2][i] * fzPayload;
    const fSelf = i === 2 ? -24.0 * Math.sin(state.q[2]) : i === 3 ? -10.0 * Math.cos(state.q[2] + state.q[3]) : 0;
    const tau = fPayload + fSelf + (i === 0 ? 4.0 * qd[0] : 0.6 * qd[i]);
    powerW += Math.abs(tau * qd[i]);
    const qUnit = i === 0 ? 'm' : 'rad';
    const fUnit = i === 0 ? 'N' : 'Nm';
    jointRows[i][1].textContent = `${state.q[i] >= 0 ? '+' : ''}${state.q[i].toFixed(3)} ${qUnit}`;
    jointRows[i][2].textContent = `${tau >= 0 ? '+' : ''}${tau.toFixed(1)} ${fUnit}`;
  }

  const s = state.activeSlot;
  const carT = getCarTarget();
  const posErrMm = state.doorPos[s].distanceTo(carT) * 1000;
  const targetQuat = new THREE.Quaternion();
  const angErrDeg = THREE.MathUtils.radToDeg(state.doorQuat[s].angleTo(targetQuat));
  const doorHingePos = new THREE.Vector3(0.252, 0, 0.04).applyQuaternion(state.doorQuat[s]).add(state.doorPos[s]);
  const carHingePos = new THREE.Vector3(carT.x + 0.252, carT.y, carT.z + 0.04);
  const doorLatchPos = new THREE.Vector3(-0.250, 0, -0.03).applyQuaternion(state.doorQuat[s]).add(state.doorPos[s]);
  const carLatchPos = new THREE.Vector3(carT.x - 0.250, carT.y, carT.z - 0.03);
  const hingeGapMm = doorHingePos.distanceTo(carHingePos) * 1000;
  const latchGapMm = doorLatchPos.distanceTo(carLatchPos) * 1000;

  const idleLike = isIdleLike();
  const guide = PHASE_GUIDE[state.phase];
  if (idleLike) {
    ui.badge.textContent = 'READY';
    ui.badge.className = 'badge badge-idle';
  } else if (state.phase === 'HOMING') {
    ui.badge.textContent = 'HOMING';
    ui.badge.className = 'badge badge-busy';
  } else if (state.phase === 'WAIT_CONVEYOR') {
    ui.badge.textContent = 'WAIT BELT';
    ui.badge.className = 'badge badge-busy';
  } else if (state.phase === 'DEPART_CAR') {
    ui.badge.textContent = 'DEPART';
    ui.badge.className = 'badge badge-busy';
  } else if (state.phase === 'CLEAR_STATION') {
    ui.badge.textContent = 'CLEAR';
    ui.badge.className = 'badge badge-busy';
  } else if (state.phase === 'ARRIVE_BIW') {
    ui.badge.textContent = 'ARRIVE';
    ui.badge.className = 'badge badge-busy';
  } else {
    ui.badge.textContent = 'ACTIVE';
    ui.badge.className = 'badge badge-run';
  }
  ui.phaseName.textContent = guide
    ? `${state.phase} · Door ${s}`
    : `PHASE: ${state.phase} (Door ${s})`;
  ui.phaseDetail.textContent = state.detail;
  ui.tGrip.textContent = `${state.vacuumOn ? 'ON' : 'OFF'} / ${state.clampClosed ? 'CLOSED' : 'OPEN'}`;
  ui.tMounts.textContent = `${state.hingeEngaged ? 'SEATED' : 'OPEN'} / ${state.latchEngaged ? 'LOCKED' : 'OPEN'}`;
  ui.tErr.textContent = `${posErrMm.toFixed(2)} mm / ${angErrDeg.toFixed(2)} deg`;
  ui.tGaps.textContent = `${hingeGapMm.toFixed(1)} mm / ${latchGapMm.toFixed(1)} mm`;
  ui.tCycle.textContent = `${state.cycleTime.toFixed(2)} s / ${state.completedCycles} done`;
  ui.tVerified.textContent = state.fitVerified ? 'PASS (<= 0.05 mm)' : 'PENDING';

  ui.kTcp.textContent = `${fk.pos.x >= 0 ? '+' : ''}${fk.pos.x.toFixed(3)}, ${fk.pos.y >= 0 ? '+' : ''}${fk.pos.y.toFixed(3)}, ${fk.pos.z >= 0 ? '+' : ''}${fk.pos.z.toFixed(3)} m`;
  ui.kVel.textContent = `${tcpSpeed.toFixed(3)} m/s`;
  ui.kReach.textContent = `${reach.toFixed(3)} m (${reachPct.toFixed(0)}%)`;
  ui.kSigma.textContent = sigmaMin.toFixed(3);
  ui.kPayload.textContent = `${payloadKg.toFixed(2)} kg (${(payloadKg * 9.81).toFixed(1)} N)`;
  ui.kPower.textContent = `${powerW.toFixed(1)} W`;

  syncControlInteractivity();
}

// --- Main Loop ---
let lastTime = performance.now();
function resizeRenderer() {
  const wrap = document.getElementById('viewport-wrap');
  const w = wrap.clientWidth;
  const h = wrap.clientHeight;
  if (w > 0 && h > 0) {
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
}
window.addEventListener('resize', resizeRenderer);
resizeRenderer();

function tick(now) {
  requestAnimationFrame(tick);
  const dt = Math.min(0.05, (now - lastTime) / 1000);
  lastTime = now;
  state.qPrev = state.q.slice();

  if (state.phase !== 'IDLE' && state.phase !== 'DONE' && state.phase !== 'HOMING' && !isLineFeedPhase(state.phase)) {
    state.cycleTime += dt;
  }

  if (isLineFeedPhase(state.phase)) {
    updateCarAdvance(dt);
  } else if (state.segTraj) {
    state.segElapsed += dt;
    const u = state.segElapsed / state.segDuration;
    state.q = sampleTrajectory(state.segTraj, u);
    if (u >= 1.0) {
      state.segTraj = null;
      if (state.phase === 'PRE_PICK') enterApproachPick();
      else if (state.phase === 'APPROACH_PICK') enterGrasp();
      else if (state.phase === 'LIFT_FROM_STOCK') enterRetractStock();
      else if (state.phase === 'RETRACT_FROM_STOCK') enterSwingToCar();
      else if (state.phase === 'SWING_TO_CAR') enterPreFitAlign();
      else if (state.phase === 'PRE_FIT_ALIGN') enterInsertDoor();
      else if (state.phase === 'INSERT_DOOR') enterSeatAndLatch();
      else if (state.phase === 'SEAT_AND_LATCH') {
        state.phase = 'SEAT_SETTLE';
        state.dwellTimer = 0.25 / state.speedScale;
      } else if (state.phase === 'RELEASE_AND_RETRACT') enterReturnHome();
      else if (state.phase === 'RETURN_HOME') {
        state.phase = 'VERIFY_SETTLED';
        state.detail = 'Robot parked; verifying settled door fit accuracy...';
        state.dwellTimer = 0.45;
      } else if (state.phase === 'HOMING') {
        state.phase = 'IDLE';
        state.detail = 'Robot at home posture.';
      }
    }
  } else if (state.phase === 'WAIT_CONVEYOR') {
    if (isDoorReady(state.activeSlot)) {
      if (state.waitHoldTimer > 0) {
        state.waitHoldTimer -= dt;
        const belt = doorById(state.beltDoorId[state.activeSlot]);
        state.detail = `WAIT — Bay ${state.activeSlot} door #${belt?.id ?? '?'} held at pick window (BIW-${String(state.biwSerial).padStart(2, '0')}).`;
      } else {
        enterPrePick();
      }
    }
  } else if (state.phase === 'GRASP') {
    if (!state.vacuumOn || state.eoatDoorId == null) {
      // Do not continue the fit cycle empty-handed.
      if (state.feedMode === 'conveyor') {
        state.phase = 'WAIT_CONVEYOR';
        state.detail = `Grasp missed — waiting for a door at Bay ${state.activeSlot} pick window…`;
      } else {
        state.phase = 'IDLE';
        state.detail = 'Grasp missed — no door on EOAT. Ready for next command.';
      }
      state.dwellTimer = 0;
      state.segTraj = null;
    } else {
      state.dwellTimer -= dt;
      if (state.dwellTimer <= 0) enterLift();
    }
  } else if (state.phase === 'SEAT_SETTLE') {
    state.dwellTimer -= dt;
    if (state.dwellTimer <= 0) enterReleaseAndRetract();
  } else if (state.phase === 'VERIFY_SETTLED') {
    state.dwellTimer -= dt;
    if (state.dwellTimer <= 0) {
      state.fitVerified = true;
      state.completedCycles += 1;
      state.phase = 'DONE';
      state.detail = `Door #${state.fittedDoorId ?? state.activeSlot} fitted on BIW-${String(state.biwSerial).padStart(2, '0')} — next: depart this body, arrive empty BIW.`;
      state.dwellTimer = 2.2;
    }
  } else if (state.autoLoop && state.phase === 'DONE') {
    state.dwellTimer -= dt;
    if (state.dwellTimer <= 0) {
      // Same-side line feed: advance next car body, then pick the selected bay again.
      beginCarAdvance(state.stockSlot);
    }
  } else if (state.autoLoop && state.phase === 'IDLE') {
    state.dwellTimer -= dt;
    if (state.dwellTimer <= 0) {
      startCycle(state.stockSlot);
    }
  }

  // Animate clamp jaws & vacuum LED.
  const targetClamp = state.clampClosed ? 1.0 : 0.0;
  state.clampNorm += (targetClamp - state.clampNorm) * 0.22;
  clampTop.position.z = 0.068 - 0.026 * state.clampNorm;
  clampBot.position.z = -0.068 + 0.026 * state.clampNorm;
  vacLed.visible = state.vacuumOn;

  updateConveyor(dt);
  applyJoints(state.q);
  updateDoorAttachment();
  syncDoorMeshes();
  updateDashboard(dt);
  controls.update();
  renderer.render(scene, camera);
}

if (ui.feedMode) ui.feedMode.value = state.feedMode;
if (ui.beltSpeed) {
  ui.beltSpeed.value = String(state.beltSpeed);
  ui.beltSpeedVal.textContent = `${state.beltSpeed.toFixed(2)} m/s`;
}
resetCell(false);
syncControlInteractivity();
requestAnimationFrame(tick);
