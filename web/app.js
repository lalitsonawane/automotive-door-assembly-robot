import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

// Exact constants mirrored from cell_spec.py (SI meters, +Z up in MuJoCo world).
// Side 0 = Right (-Y) station; Side 1 = Left (+Y) station mirrored across CAR_BASE_Y.
const STOCK_BAY_X = [-0.34, 0.34];
const CAR_BASE_Y = 0.86;
const ROBOT_Y = [0.0, 2 * CAR_BASE_Y]; // [0.0, 1.72]
const STOCK_DOOR_Y = [-0.58, 2 * CAR_BASE_Y + 0.58]; // [-0.58, +2.30]
const STOCK_DOOR_Z = 0.48;
const CAR_DOOR_REL_Y = [-0.34, 0.34];
const CAR_DOOR_Z = 0.48;
const MAX_ARM_REACH_M = 1.016;
const DOOR_MASS_KG = 6.5;

// Line-side conveyors (browser twin): doors travel +X toward bay pick windows on both sides.
const CONVEYOR_Y = [STOCK_DOOR_Y[0] - 0.02, STOCK_DOOR_Y[1] + 0.02]; // [-0.60, +2.32]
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
const CAR_LINE_DEPART_X = 3.35; // Far enough that departure reads as leave-station, not a snap reset
const CAR_LINE_ARRIVE_X = -3.35;
const CAR_CONVEYOR_DECK_Z = 0.042;
const CAR_BELT_LENGTH_M = 6.80;
const CAR_BELT_UV_REPEAT_X = 10;
const CAR_WAIT_X = -1.95; // Upstream stop gate where next BIW waits until green signal
const CAR_SPAWN_X = -3.55;
const CAR_MIN_GAP = 1.75; // > 1.44 m car BIW length so consecutive cars never overlap
const CAR_WAIT_SPEED = 0.90; // m/s feed speed along car conveyor up to stop gate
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

const camera = new THREE.PerspectiveCamera(46, 1, 0.05, 45);
camera.position.set(2.55, 2.25, 1.60);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
// Target centered on the car conveyor between both robot stations (-Y and +Y).
controls.target.set(-0.20, 0.45, -CAR_BASE_Y);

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
  new THREE.PlaneGeometry(11, 11),
  new THREE.MeshStandardMaterial({ color: 0x2a2f37, roughness: 0.85, metalness: 0.1 })
);
floorMesh.position.set(0, CAR_BASE_Y, 0);
floorMesh.receiveShadow = true;
worldRoot.add(floorMesh);

const grid = new THREE.GridHelper(8, 32, 0x455264, 0x313a47);
grid.rotation.x = Math.PI / 2;
grid.position.set(0, CAR_BASE_Y, 0.001);
worldRoot.add(grid);

for (const [pos, size] of [
  [[0, -0.85, 0.002], [1.15, 0.018, 0.002]],
  [[0, 2.57, 0.002], [1.15, 0.018, 0.002]],
  [[-1.15, CAR_BASE_Y, 0.002], [0.018, 1.71, 0.002]],
  [[1.15, CAR_BASE_Y, 0.002], [0.018, 1.71, 0.002]],
]) {
  addBox(worldRoot, size, pos, MAT.safetyYellow);
}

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

function makeIdBadgeTexture(label, bg = '#0d1118', fg = '#f5f7fa') {
  const c = document.createElement('canvas');
  c.width = 160;
  c.height = 80;
  const ctx = c.getContext('2d');
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, 160, 80);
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

// --- Automotive Doors (side 0 = Right -Y door, side 1 = Left +Y door) ---
function buildDoor(paintMat, doorId, side = 0) {
  const grp = new THREE.Group();
  const sx = side === 1 ? -1 : 1; // Mirror hinge/latch/mirror X for left-side door
  addBox(grp, [0.24, 0.022, 0.14], [0, 0, -0.04], paintMat);
  addBox(grp, [0.015, 0.015, 0.10], [0.225, 0, 0.19], paintMat);
  addBox(grp, [0.015, 0.015, 0.10], [-0.225, 0, 0.19], paintMat);
  addBox(grp, [0.240, 0.015, 0.015], [0, 0, 0.28], paintMat);
  addBox(grp, [0.205, 0.004, 0.085], [0, 0, 0.185], MAT.glass);
  addBox(grp, [0.042, 0.008, 0.011], [sx * -0.155, -0.027, 0.015], MAT.darkSteel);
  addBox(grp, [0.026, 0.022, 0.018], [sx * 0.175, -0.040, 0.110], MAT.darkSteel);
  addBox(grp, [0.120, 0.004, 0.036], [0, -0.026, 0], MAT.darkSteel);
  addCylZ(grp, 0.007, 0.016, [sx * 0.252, 0, 0.03], MAT.brushedAlu);
  addCylZ(grp, 0.007, 0.016, [sx * 0.252, 0, -0.11], MAT.brushedAlu);
  addCylZ(grp, 0.006, 0.010, [sx * -0.248, 0, -0.03], MAT.brushedAlu, [0, Math.PI / 2, 0]);
  const badge = new THREE.Mesh(
    new THREE.PlaneGeometry(0.09, 0.036),
    new THREE.MeshBasicMaterial({ map: makeIdBadgeTexture(`#${doorId}`), toneMapped: false, side: THREE.DoubleSide })
  );
  badge.position.set(0, -0.0235, 0.015);
  badge.rotation.set(Math.PI / 2, 0, 0);
  grp.add(badge);
  return grp;
}

const DOOR_POOL_PER_LANE = 4;
let doorIdSeq = 0;

function buildStationHardware(side) {
  const robotY = ROBOT_Y[side];
  const stockY = STOCK_DOOR_Y[side];
  const convY = CONVEYOR_Y[side];

  // Static Rail Bed
  const railBase = new THREE.Group();
  railBase.position.set(0, robotY, 0);
  worldRoot.add(railBase);
  addBox(railBase, [0.74, 0.14, 0.035], [0, 0, 0.035], MAT.darkSteel);
  addBox(railBase, [0.72, 0.018, 0.012], [0, 0.09, 0.080], MAT.brushedAlu);
  addBox(railBase, [0.72, 0.018, 0.012], [0, -0.09, 0.080], MAT.brushedAlu);
  addBox(railBase, [0.02, 0.14, 0.020], [-0.72, 0, 0.085], MAT.safetyYellow);
  addBox(railBase, [0.02, 0.14, 0.020], [0.72, 0, 0.085], MAT.safetyYellow);

  // Articulated 7-DOF Robot Hierarchy
  const carriageGrp = new THREE.Group();
  carriageGrp.position.set(0, robotY, 0.092);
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

  const eoatGrp = new THREE.Group();
  eoatGrp.name = `eoat_side_${side}`;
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

  // Stock Rack
  const rackGrp = new THREE.Group();
  rackGrp.position.set(0, stockY, 0);
  worldRoot.add(rackGrp);
  addBox(rackGrp, [0.64, 0.14, 0.025], [0, 0, 0.025], MAT.darkSteel);
  for (const px of [-0.58, -0.04, 0.04, 0.58]) {
    addBox(rackGrp, [0.025, 0.11, 0.12], [px, 0, 0.15], MAT.darkSteel);
  }
  const backY = side === 0 ? -0.056 : 0.056;
  const frontLipY = side === 0 ? 0.036 : -0.036;
  STOCK_BAY_X.forEach((bx) => {
    addBox(rackGrp, [0.22, 0.045, 0.015], [bx, 0, 0.2845], MAT.rubberBlack);
    addBox(rackGrp, [0.18, 0.008, 0.015], [bx, frontLipY, 0.300], MAT.safetyYellow);
    for (const ox of [-0.14, 0.14]) {
      addBox(rackGrp, [0.018, 0.016, 0.19], [bx + ox, backY, 0.47], MAT.darkSteel);
    }
    for (const ox of [-0.265, 0.265]) {
      addBox(rackGrp, [0.010, 0.045, 0.022], [bx + ox, 0, 0.305], MAT.safetyYellow);
    }
  });

  // Line-side door conveyor
  const conveyorGrp = new THREE.Group();
  conveyorGrp.name = `conveyor_side_${side}`;
  conveyorGrp.position.set(0, convY, 0);
  worldRoot.add(conveyorGrp);

  const beltScrollTexture = makeScrollingBeltTexture();
  const beltDeckMat = new THREE.MeshStandardMaterial({
    map: beltScrollTexture,
    color: 0xffffff,
    metalness: 0.04,
    roughness: 0.95,
  });

  addBox(conveyorGrp, [1.90, 0.16, 0.045], [-0.70, 0, CONVEYOR_DECK_Z - 0.060], MAT.darkSteel);
  addBox(conveyorGrp, [1.86, 0.138, 0.012], [-0.70, 0, CONVEYOR_DECK_Z - 0.010], MAT.rubberBlack);
  const beltSurface = new THREE.Mesh(new THREE.PlaneGeometry(3.72, 0.272), beltDeckMat);
  beltSurface.position.set(-0.70, 0, CONVEYOR_DECK_Z + 0.003);
  beltSurface.receiveShadow = true;
  conveyorGrp.add(beltSurface);
  addBox(conveyorGrp, [1.86, 0.012, 0.030], [-0.70, 0.155, CONVEYOR_DECK_Z + 0.030], MAT.brushedAlu);
  addBox(conveyorGrp, [1.86, 0.012, 0.030], [-0.70, -0.155, CONVEYOR_DECK_Z + 0.030], MAT.brushedAlu);
  for (const px of [-2.30, -1.50, -0.70, 0.10, 0.85]) {
    addBox(conveyorGrp, [0.035, 0.04, CONVEYOR_DECK_Z * 0.45], [px, 0.12, CONVEYOR_DECK_Z * 0.45], MAT.darkSteel);
    addBox(conveyorGrp, [0.035, 0.04, CONVEYOR_DECK_Z * 0.45], [px, -0.12, CONVEYOR_DECK_Z * 0.45], MAT.darkSteel);
  }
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
  addBox(conveyorGrp, [0.08, 0.16, 0.09], [-2.55, 0, CONVEYOR_DECK_Z + 0.10], MAT.safetyYellow);
  const markerY = side === 0 ? 0.178 : -0.178;
  STOCK_BAY_X.forEach((bx, idx) => {
    addBox(conveyorGrp, [0.035, 0.014, 0.04], [bx, markerY, CONVEYOR_DECK_Z + 0.055], MAT.safetyYellow);
    addBox(conveyorGrp, [0.012, 0.012, 0.035], [bx, markerY, CONVEYOR_DECK_Z + 0.10], idx === 0 ? MAT.doorBlue : MAT.doorCrimson);
  });
  conveyorGrp.visible = false;

  // Per-station Door Pool (4 Blue + 4 Crimson)
  const doorPool = [];
  const defaultQuat = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), side === 0 ? Math.PI : 0);
  for (let lane = 0; lane < 2; lane++) {
    for (let n = 0; n < DOOR_POOL_PER_LANE; n++) {
      const tint = DOOR_TINTS[lane][n % DOOR_TINTS[lane].length];
      const paint = new THREE.MeshStandardMaterial({ color: tint, metalness: 0.55, roughness: 0.26 });
      const id = doorIdSeq++;
      const mesh = buildDoor(paint, id, side);
      mesh.visible = false;
      worldRoot.add(mesh);
      doorPool.push({
        id,
        side,
        lane,
        mesh,
        status: 'free',
        pos: new THREE.Vector3(),
        quat: defaultQuat.clone(),
        heldAtWindow: false,
        ready: false,
        clearing: false,
      });
    }
  }

  return {
    side,
    label: side === 0 ? 'Right (-Y)' : 'Left (+Y)',
    shortLabel: side === 0 ? 'R' : 'L',
    carriageGrp,
    j1Grp,
    j2Grp,
    j3Grp,
    j4Grp,
    j5Grp,
    j6Grp,
    eoatGrp,
    clampTop,
    clampBot,
    vacLed,
    rackGrp,
    conveyorGrp,
    beltScrollTexture,
    conveyorRollers,
    rollerRadius,
    doorPool,
  };
}

const stationHW = [buildStationHardware(0), buildStationHardware(1)];

function allDoorPools() {
  return [...stationHW[0].doorPool, ...stationHW[1].doorPool];
}
function doorById(id) {
  if (id == null) return null;
  for (const hw of stationHW) {
    const found = hw.doorPool.find((d) => d.id === id);
    if (found) return found;
  }
  return null;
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

// --- Car Assembly Line Conveyor + Station Signal Tower + BIW Pool ---
const carConveyorGrp = new THREE.Group();
carConveyorGrp.name = 'carConveyor';
carConveyorGrp.position.set(0, CAR_BASE_Y, 0);
worldRoot.add(carConveyorGrp);

function makeCarBeltTexture() {
  const c = document.createElement('canvas');
  c.width = 512;
  c.height = 128;
  const ctx = c.getContext('2d');
  const grad = ctx.createLinearGradient(0, 0, 0, 128);
  grad.addColorStop(0, '#20252d');
  grad.addColorStop(0.5, '#171b21');
  grad.addColorStop(1, '#20252d');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, 512, 128);
  // Subtle guide tracks & slat joints (scrolls +X in 1:1 sync with moving cars).
  ctx.fillStyle = 'rgba(255, 255, 255, 0.06)';
  ctx.fillRect(0, 16, 512, 6);
  ctx.fillRect(0, 106, 512, 6);
  ctx.fillStyle = 'rgba(255, 255, 255, 0.11)';
  for (let i = 0; i < 16; i++) {
    ctx.fillRect(i * 32 + 12, 6, 3, 116);
  }
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(CAR_BELT_UV_REPEAT_X, 1);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

const carBeltScrollTexture = makeCarBeltTexture();
const carBeltDeckMat = new THREE.MeshStandardMaterial({
  map: carBeltScrollTexture,
  color: 0xffffff,
  metalness: 0.08,
  roughness: 0.88,
});

// Low-profile skid conveyor bed under BIW skids (top at z = CAR_CONVEYOR_DECK_Z = 0.042 m).
addBox(carConveyorGrp, [CAR_BELT_LENGTH_M * 0.5, 0.37, 0.018], [-0.10, 0, 0.018], MAT.darkSteel);
addBox(carConveyorGrp, [CAR_BELT_LENGTH_M * 0.5, 0.020, 0.025], [-0.10, 0.38, 0.025], MAT.brushedAlu);
addBox(carConveyorGrp, [CAR_BELT_LENGTH_M * 0.5, 0.020, 0.025], [-0.10, -0.38, 0.025], MAT.brushedAlu);
const carBeltSurface = new THREE.Mesh(new THREE.PlaneGeometry(CAR_BELT_LENGTH_M, 0.70), carBeltDeckMat);
carBeltSurface.position.set(-0.10, 0, CAR_CONVEYOR_DECK_Z - 0.002);
carBeltSurface.receiveShadow = true;
carConveyorGrp.add(carBeltSurface);

const carConveyorRollers = [];
const carRollerRadius = 0.032;
for (const px of [-3.46, 3.26]) {
  const rGeo = new THREE.CylinderGeometry(carRollerRadius, carRollerRadius, 0.68, 20);
  const roller = new THREE.Mesh(rGeo, MAT.brushedAlu);
  roller.position.set(px, 0, CAR_CONVEYOR_DECK_Z - carRollerRadius + 0.002);
  roller.castShadow = true;
  roller.receiveShadow = true;
  carConveyorGrp.add(roller);
  carConveyorRollers.push(roller);
}

// Upstream wait-gate stanchion (marks where next BIW holds until green station signal).
addBox(carConveyorGrp, [0.025, 0.025, 0.16], [CAR_WAIT_X + 0.78, 0.42, 0.16], MAT.safetyYellow);
addBox(carConveyorGrp, [0.014, 0.08, 0.014], [CAR_WAIT_X + 0.78, 0.35, 0.28], MAT.safetyYellow);
// Station clamp markers.
for (const mx of [-0.74, 0.74]) {
  addBox(carConveyorGrp, [0.028, 0.018, 0.05], [mx, 0.41, 0.05], MAT.safetyYellow);
}

// --- Station Signal Tower (Red / Amber / Green Andon stack at car station) ---
const signalTowerGrp = new THREE.Group();
signalTowerGrp.name = 'stationSignalTower';
signalTowerGrp.position.set(0.86, CAR_BASE_Y + 0.48, 0);
worldRoot.add(signalTowerGrp);
addBox(signalTowerGrp, [0.08, 0.08, 0.018], [0, 0, 0.018], MAT.darkSteel);
addCylZ(signalTowerGrp, 0.022, 0.46, [0, 0, 0.48], MAT.darkSteel);
// Base collar & top cap + dark separator rings between the 3 full-360° beacon lenses.
addCylZ(signalTowerGrp, 0.062, 0.014, [0, 0, 0.945], MAT.darkSteel);
addCylZ(signalTowerGrp, 0.062, 0.010, [0, 0, 1.055], MAT.darkSteel);
addCylZ(signalTowerGrp, 0.062, 0.010, [0, 0, 1.165], MAT.darkSteel);
addCylZ(signalTowerGrp, 0.062, 0.014, [0, 0, 1.275], MAT.darkSteel);

const signalSpec = {
  red: { z: 1.22, onColor: 0xff3b3b, offColor: 0x3a1416, emissive: 0xff2222 },
  amber: { z: 1.11, onColor: 0xffc42e, offColor: 0x3a2c12, emissive: 0xffaa00 },
  green: { z: 1.00, onColor: 0x28eb7a, offColor: 0x103320, emissive: 0x18e06c },
};
const signalMaterials = {
  red: new THREE.MeshStandardMaterial({
    color: signalSpec.red.onColor,
    emissive: signalSpec.red.emissive,
    emissiveIntensity: 2.2,
    roughness: 0.22,
    metalness: 0.05,
  }),
  amber: new THREE.MeshStandardMaterial({
    color: signalSpec.amber.offColor,
    emissive: signalSpec.amber.emissive,
    emissiveIntensity: 0.05,
    roughness: 0.22,
    metalness: 0.05,
  }),
  green: new THREE.MeshStandardMaterial({
    color: signalSpec.green.offColor,
    emissive: signalSpec.green.emissive,
    emissiveIntensity: 0.05,
    roughness: 0.22,
    metalness: 0.05,
  }),
};
for (const key of ['red', 'amber', 'green']) {
  const lens = addCylZ(signalTowerGrp, 0.056, 0.044, [0, 0, signalSpec[key].z], signalMaterials[key]);
  lens.castShadow = false;
}
const signalGlowLight = new THREE.PointLight(signalSpec.red.onColor, 1.1, 1.8);
signalGlowLight.position.set(0, -0.10, signalSpec.red.z);
signalTowerGrp.add(signalGlowLight);

function setStationSignal(color) {
  state.stationSignal = color;
  for (const key of ['red', 'amber', 'green']) {
    const active = key === color;
    const mat = signalMaterials[key];
    mat.color.setHex(active ? signalSpec[key].onColor : signalSpec[key].offColor);
    mat.emissiveIntensity = active ? 2.4 : 0.04;
  }
  signalGlowLight.color.setHex(signalSpec[color].onColor);
  signalGlowLight.position.z = signalSpec[color].z;
}

function buildCarBiw(serial) {
  const grp = new THREE.Group();
  // Skid runners riding cleanly on top of the car conveyor deck (CAR_CONVEYOR_DECK_Z = 0.042).
  addBox(grp, [0.62, 0.032, 0.012], [0, -0.26, CAR_CONVEYOR_DECK_Z + 0.012], MAT.darkSteel);
  addBox(grp, [0.62, 0.032, 0.012], [0, 0.26, CAR_CONVEYOR_DECK_Z + 0.012], MAT.darkSteel);
  for (const [sx, sy] of [[-0.55, -0.26], [-0.55, 0.26], [0.55, -0.26], [0.55, 0.26]]) {
    addCylZ(grp, 0.040, 0.092, [sx, sy, 0.152], MAT.safetyYellow);
  }
  for (const [pos, size] of [
    [[0, 0, 0.245], [0.72, 0.34, 0.025]],
    [[0.51, 0, 0.42], [0.21, 0.34, 0.15]],
    [[-0.51, 0, 0.45], [0.21, 0.34, 0.18]],
    [[-0.02, 0, 0.838], [0.35, 0.34, 0.022]],
    // Right (-Y) door aperture (CAR_DOOR_REL_Y[0] = -0.34)
    [[0, CAR_DOOR_REL_Y[0], 0.265], [0.31, 0.034, 0.028]],
    [[0.315, CAR_DOOR_REL_Y[0], 0.555], [0.032, 0.034, 0.275]],
    [[-0.315, CAR_DOOR_REL_Y[0], 0.555], [0.032, 0.034, 0.275]],
    [[0, CAR_DOOR_REL_Y[0], 0.838], [0.35, 0.034, 0.022]],
    // Left (+Y) door aperture (CAR_DOOR_REL_Y[1] = +0.34)
    [[0, CAR_DOOR_REL_Y[1], 0.265], [0.31, 0.034, 0.028]],
    [[0.315, CAR_DOOR_REL_Y[1], 0.555], [0.032, 0.034, 0.275]],
    [[-0.315, CAR_DOOR_REL_Y[1], 0.555], [0.032, 0.034, 0.275]],
    [[0, CAR_DOOR_REL_Y[1], 0.838], [0.35, 0.034, 0.022]],
  ]) {
    addBox(grp, size, pos, MAT.carBiwWhite);
  }
  addBox(grp, [0.008, 0.30, 0.16], [0.31, 0, 0.68], MAT.glass, [0, -0.62, 0]);
  addBox(grp, [0.008, 0.30, 0.14], [-0.36, 0, 0.69], MAT.glass, [0, 0.72, 0]);
  for (const dy of CAR_DOOR_REL_Y) {
    addBox(grp, [0.012, 0.018, 0.006], [0.264, dy, 0.52 - 0.042], MAT.darkSteel);
    addBox(grp, [0.012, 0.018, 0.006], [0.264, dy, 0.38 - 0.042], MAT.darkSteel);
    addBox(grp, [0.010, 0.016, 0.016], [-0.264, dy, 0.45], MAT.darkSteel);
  }

  const badgeMat = new THREE.MeshBasicMaterial({
    map: makeIdBadgeTexture(`BIW-${String(serial).padStart(2, '0')}`, '#1a2330', '#e8eef7'),
    toneMapped: false,
  });
  const badge = new THREE.Mesh(new THREE.PlaneGeometry(0.28, 0.12), badgeMat);
  badge.position.set(0.0, 0.0, 0.87);
  badge.rotation.x = -Math.PI / 2;
  grp.add(badge);
  return { grp, badgeMat };
}

const CAR_POOL_SIZE = 3;
/** @type {{ id: number, serial: number, grp: THREE.Group, badgeMat: THREE.MeshBasicMaterial, status: 'free'|'waiting'|'arriving'|'station'|'departing', x: number, yOffset: number, fittedDoorIds: (number|null)[] }[]} */
const carPool = [];
for (let i = 0; i < CAR_POOL_SIZE; i++) {
  const { grp, badgeMat } = buildCarBiw(i + 1);
  grp.visible = false;
  worldRoot.add(grp);
  carPool.push({
    id: i,
    serial: i + 1,
    grp,
    badgeMat,
    status: 'free',
    x: 0,
    yOffset: 0,
    fittedDoorIds: [null, null],
  });
}

function carByStatus(status) {
  return carPool.find((c) => c.status === status) || null;
}

function setCarSerial(car, serial) {
  if (!car) return;
  car.serial = serial;
  car.badgeMat.map?.dispose();
  car.badgeMat.map = makeIdBadgeTexture(`BIW-${String(serial).padStart(2, '0')}`, '#1a2330', '#e8eef7');
  car.badgeMat.needsUpdate = true;
}

function releaseCarToPool(car) {
  if (!car) return;
  for (let side = 0; side < 2; side++) {
    if (car.fittedDoorIds[side] != null) {
      releaseDoorToPool(doorById(car.fittedDoorIds[side]));
      car.fittedDoorIds[side] = null;
    }
  }
  car.status = 'free';
  car.x = 0;
  car.yOffset = 0;
  car.grp.visible = false;
}

function acquireCar(serial, status, x, yOffset = 0) {
  const car = carPool.find((c) => c.status === 'free');
  if (!car) return null;
  setCarSerial(car, serial);
  car.status = status;
  car.x = x;
  car.yOffset = yOffset;
  car.fittedDoorIds = [null, null];
  car.grp.visible = true;
  return car;
}

// --- Analytical 7-DOF Kinematics + Jacobian DLS IK in MuJoCo Frame ---
function applyJoints(hw, q) {
  hw.carriageGrp.position.x = q[0];
  hw.j1Grp.rotation.z = q[1];
  hw.j2Grp.rotation.y = q[2];
  hw.j3Grp.rotation.y = q[3];
  hw.j4Grp.rotation.x = q[4];
  hw.j5Grp.rotation.y = q[5];
  hw.j6Grp.rotation.x = q[6];
}

function forwardKinematics(q, side = 0) {
  // Analytical FK in MuJoCo world frame for eoat_suction_site on station `side` (0=-Y, 1=+Y).
  const c1 = Math.cos(q[1]), s1 = Math.sin(q[1]);
  const phi23 = q[2] + q[3];
  const rElb = 0.06 + 0.42 * Math.sin(q[2]);
  const zElb = 0.480 + 0.42 * Math.cos(q[2]);
  const rW = rElb + 0.38 * Math.cos(phi23);
  const zW = zElb - 0.38 * Math.sin(phi23);

  const R1 = new THREE.Matrix4().makeRotationZ(q[1]);
  const R23 = new THREE.Matrix4().makeRotationY(phi23);
  const R4 = new THREE.Matrix4().makeRotationX(q[4]);
  const R5 = new THREE.Matrix4().makeRotationY(q[5]);
  const R6 = new THREE.Matrix4().makeRotationX(q[6]);
  const R_ee = new THREE.Matrix4().multiply(R1).multiply(R23).multiply(R4).multiply(R5).multiply(R6);

  const eeOffset = new THREE.Vector3(0.161, 0, 0).applyMatrix4(R_ee);
  const pos = new THREE.Vector3(
    q[0] + rW * c1 + eeOffset.x,
    ROBOT_Y[side] + rW * s1 + eeOffset.y,
    zW + eeOffset.z
  );

  const e = R_ee.elements;
  const xAxis = new THREE.Vector3(e[0], e[1], e[2]);
  const yAxis = new THREE.Vector3(e[4], e[5], e[6]);
  const zAxis = new THREE.Vector3(e[8], e[9], e[10]);
  return { pos, xAxis, yAxis, zAxis, R_ee };
}

function computeJacobian(q, side = 0) {
  const eps = 1e-5;
  const fk0 = forwardKinematics(q, side);
  const Jp = Array.from({ length: 3 }, () => new Array(7).fill(0));
  const Jr = Array.from({ length: 3 }, () => new Array(7).fill(0));
  for (let j = 0; j < 7; j++) {
    const qp = q.slice();
    qp[j] += eps;
    const fkp = forwardKinematics(qp, side);
    Jp[0][j] = (fkp.pos.x - fk0.pos.x) / eps;
    Jp[1][j] = (fkp.pos.y - fk0.pos.y) / eps;
    Jp[2][j] = (fkp.pos.z - fk0.pos.z) / eps;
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

function solveIK(targetPos, targetXDir, targetZDir, qSeed, railPref = null, side = 0) {
  const q = qSeed.slice();
  const xDes = targetXDir.clone().normalize();
  const zDes = targetZDir.clone().addScaledVector(xDes, -targetZDir.dot(xDes)).normalize();
  const yDes = new THREE.Vector3().crossVectors(zDes, xDes).normalize();
  const prefRail = railPref !== null ? railPref : targetPos.x;

  for (let it = 0; it < 45; it++) {
    const { Jp, Jr, fk0 } = computeJacobian(q, side);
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

// --- Simulation State & Dual-Side Pick-and-Fit FSM ---
function createStationState(side) {
  const hw = stationHW[side];
  const defaultQuat = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), side === 0 ? Math.PI : 0);
  return {
    side,
    hw,
    label: hw.label,
    shortLabel: hw.shortLabel,
    beltTravel: 0.0,
    doorReady: [false, false],
    doorOnBelt: [false, false],
    doorHeldAtWindow: [false, false],
    waitHoldTimer: 0,
    eoatDoorId: null,
    fittedDoorId: null,
    beltDoorId: [null, null],
    q: HOME_Q.slice(),
    qPrev: HOME_Q.slice(),
    clampNorm: 0.0,
    phase: 'IDLE',
    detail: 'Ready to pick door from stock.',
    activeSlot: 0,
    vacuumOn: false,
    clampClosed: false,
    hingeEngaged: false,
    latchEngaged: false,
    fitVerified: false,
    cycleTime: 0.0,
    dwellTimer: 0.0,
    segTraj: null,
    segDuration: 1.0,
    segElapsed: 0.0,
    doorPos: [
      new THREE.Vector3(STOCK_BAY_X[0], STOCK_DOOR_Y[side], STOCK_DOOR_Z),
      new THREE.Vector3(STOCK_BAY_X[1], STOCK_DOOR_Y[side], STOCK_DOOR_Z),
    ],
    doorQuat: [defaultQuat.clone(), defaultQuat.clone()],
    fittedSlot: null,
  };
}

const stations = [createStationState(0), createStationState(1)];

const state = {
  autoLoop: true,
  stockSlot: 0,
  speedScale: 1.0,
  carXOffset: 0.0,
  carYOffset: 0.0,
  feedMode: 'rack', // 'rack' | 'conveyor'
  beltSpeed: CONVEYOR_DEFAULT_SPEED,
  carBeltTravel: 0.0,
  stationSignal: 'red', // 'red' | 'amber' | 'green'
  carLineX: 0.0,
  carAdvance: null, // { stage, t, dur, departStartX, arriveStartX, stepDx } | null
  linePhase: null, // null | 'DEPART_CAR' | 'CLEAR_STATION' | 'ARRIVE_BIW'
  pendingPickSlot: null,
  biwSerial: 1,
  nextBiwSerial: 3,
  unlatched: false,
  swingAngle: 0.0,
  completedCycles: 0,
  dwellTimer: 0.6,
  biwDoneCounted: false,
};

function primaryStation() {
  return stations[0];
}

function cellPhase() {
  if (state.linePhase) return state.linePhase;
  const s0 = stations[0].phase;
  const s1 = stations[1].phase;
  if (s0 === s1) return s0;
  if (s0 !== 'IDLE' && s0 !== 'DONE') return s0;
  if (s1 !== 'IDLE' && s1 !== 'DONE') return s1;
  return s0 === 'DONE' && s1 === 'DONE' ? 'DONE' : s0;
}

function allStationsDone() {
  return stations.every((st) => st.phase === 'DONE');
}

function allStationsFitted() {
  return stations.every((st) => st.fittedSlot !== null);
}

function anyStationFitted() {
  return stations.some((st) => st.fittedSlot !== null);
}

function isIdleLike() {
  if (state.linePhase) return false;
  return stations.every((st) => st.phase === 'IDLE' || st.phase === 'DONE');
}

function isCycleBusy() {
  return !isIdleLike();
}

function isCarryingDoor() {
  return stations.some((st) => st.vacuumOn && st.eoatDoorId != null);
}

function carWorldX() {
  const stCar = carByStatus('station');
  if (stCar) return stCar.x + state.carXOffset;
  return state.carXOffset + state.carLineX;
}

function computeStationSignal() {
  if (state.linePhase === 'DEPART_CAR' || state.linePhase === 'CLEAR_STATION' || allStationsDone()) {
    return 'green';
  }
  if (
    state.linePhase === 'ARRIVE_BIW'
    || (stations.some((st) => st.phase === 'VERIFY_SETTLED')
      && stations.every((st) => st.phase === 'VERIFY_SETTLED' || st.phase === 'DONE'))
  ) {
    return 'amber';
  }
  return 'red';
}

function stockDoorQuat(side) {
  return new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), side === 0 ? Math.PI : 0);
}

function syncLaneFlags(st, slot) {
  const belt = doorById(st.beltDoorId[slot]);
  st.doorOnBelt[slot] = !!(belt && belt.status === 'belt');
  st.doorReady[slot] = !!(belt && belt.ready);
  st.doorHeldAtWindow[slot] = !!(belt && belt.heldAtWindow);
  if (belt && belt.status === 'belt') {
    st.doorPos[slot].copy(belt.pos);
    st.doorQuat[slot].copy(belt.quat);
  }
}

function syncDoorMeshes() {
  const onConveyor = state.feedMode === 'conveyor';
  for (const st of stations) {
    for (const d of st.hw.doorPool) {
      if (d.status === 'free') {
        if (d.mesh.parent !== worldRoot) worldRoot.add(d.mesh);
        d.mesh.visible = false;
        continue;
      }
      d.mesh.visible = true;
      if (d.status === 'eoat' && d.mesh.parent === st.hw.eoatGrp) {
        continue;
      }
      if (d.mesh.parent !== worldRoot) worldRoot.add(d.mesh);
      d.mesh.position.copy(d.pos);
      d.mesh.quaternion.copy(d.quat);
    }
    st.hw.conveyorGrp.visible = onConveyor;
    st.hw.rackGrp.visible = !onConveyor;
  }
  for (const car of carPool) {
    if (car.status === 'free') {
      car.grp.visible = false;
      continue;
    }
    car.grp.visible = true;
    const cx = car.status === 'station' ? car.x + state.carXOffset : car.x;
    const cy = car.status === 'station' ? CAR_BASE_Y + state.carYOffset : CAR_BASE_Y + car.yOffset;
    car.grp.position.set(cx, cy, 0);
  }
}

function clearStationDoorsToPool(st) {
  for (const d of st.hw.doorPool) releaseDoorToPool(d);
  st.beltDoorId = [null, null];
  st.eoatDoorId = null;
  st.fittedDoorId = null;
}

function placeDoorOnRack(st, slot) {
  for (const d of st.hw.doorPool) {
    if (d.lane === slot && (d.status === 'belt' || d.status === 'rack')) releaseDoorToPool(d);
  }
  if (st.beltDoorId[slot] != null) st.beltDoorId[slot] = null;
  let door = st.hw.doorPool.find((d) => d.lane === slot && d.status === 'free');
  if (!door) door = st.hw.doorPool.find((d) => d.lane === slot);
  door.status = 'rack';
  door.heldAtWindow = false;
  door.ready = true;
  door.clearing = false;
  door.pos.set(STOCK_BAY_X[slot], STOCK_DOOR_Y[st.side], STOCK_DOOR_Z);
  door.quat.copy(stockDoorQuat(st.side));
  door.mesh.visible = true;
  st.beltDoorId[slot] = null;
  st.doorOnBelt[slot] = false;
  st.doorReady[slot] = true;
  st.doorHeldAtWindow[slot] = false;
  st.doorPos[slot].copy(door.pos);
  st.doorQuat[slot].copy(door.quat);
}

function effectiveConveyorSlot(st) {
  if (state.linePhase && state.pendingPickSlot != null) {
    return state.pendingPickSlot;
  }
  if (st.phase !== 'IDLE' && st.phase !== 'DONE' && st.phase !== 'HOMING') {
    return st.activeSlot;
  }
  return state.stockSlot;
}

function spawnDoorOnConveyor(st, slot, { forceNew = false, spawnX = null } = {}) {
  const existing = doorById(st.beltDoorId[slot]);
  if (existing && existing.status === 'belt' && !existing.clearing && !forceNew) {
    syncLaneFlags(st, slot);
    return existing;
  }
  if (existing && existing.status === 'belt' && !existing.clearing && forceNew) {
    syncLaneFlags(st, slot);
    return existing;
  }

  const targetX = spawnX !== null ? spawnX : CONVEYOR_UPSTREAM_SPAWN_X;
  const activeBelt = st.hw.doorPool.filter((d) => d.status === 'belt');
  const minBeltX = activeBelt.length ? Math.min(...activeBelt.map((d) => d.pos.x)) : Infinity;
  if (minBeltX - targetX < CONVEYOR_MIN_DOOR_GAP) {
    syncLaneFlags(st, slot);
    return null;
  }

  const door = st.hw.doorPool.find((d) => d.lane === slot && d.status === 'free') || null;
  if (!door) {
    console.warn(`[conveyor side ${st.side}] door pool exhausted for lane ${slot}`);
    syncLaneFlags(st, slot);
    return null;
  }
  door.status = 'belt';
  door.heldAtWindow = false;
  door.ready = false;
  door.clearing = false;
  door.pos.set(targetX, STOCK_DOOR_Y[st.side], CONVEYOR_DOOR_Z);
  door.quat.copy(stockDoorQuat(st.side));
  door.mesh.visible = true;
  st.beltDoorId[slot] = door.id;
  syncLaneFlags(st, slot);
  return door;
}

function isDoorReady(st, slot) {
  if (state.feedMode !== 'conveyor') return true;
  const belt = doorById(st.beltDoorId[slot]);
  return !!(belt && belt.status === 'belt' && !belt.clearing && belt.ready);
}

function beltVelocity() {
  return state.beltSpeed * state.speedScale;
}

function conveyorBeltRunning() {
  return state.feedMode === 'conveyor';
}

function updateBeltVisuals(st, dt, running) {
  const v = running ? beltVelocity() : 0;
  st.beltTravel += v * dt;
  const uvShift = (st.beltTravel * BELT_UV_REPEAT_X) / BELT_LENGTH_M;
  st.hw.beltScrollTexture.offset.x = ((-uvShift % 1) + 1) % 1;
  st.hw.beltScrollTexture.needsUpdate = true;
  const omega = v / st.hw.rollerRadius;
  for (const roller of st.hw.conveyorRollers) {
    roller.rotation.y += omega * dt;
  }
}

function updateStationConveyor(st, dt) {
  if (state.feedMode !== 'conveyor') {
    updateBeltVisuals(st, dt, false);
    return;
  }
  const running = conveyorBeltRunning();
  const v = beltVelocity();
  updateBeltVisuals(st, dt, running);

  const targetSlot = effectiveConveyorSlot(st);
  if (targetSlot === 1) {
    const door0 = doorById(st.beltDoorId[0]);
    if (door0 && door0.status === 'belt' && !door0.clearing) {
      door0.clearing = true;
      door0.heldAtWindow = false;
      door0.ready = false;
      st.beltDoorId[0] = null;
    }
  }

  const activeBelt = doorById(st.beltDoorId[targetSlot]);
  if (!activeBelt || activeBelt.status !== 'belt' || activeBelt.clearing) {
    spawnDoorOnConveyor(st, targetSlot);
  }
  if (targetSlot === 0) {
    const door1 = doorById(st.beltDoorId[1]);
    if (!door1 || door1.status !== 'belt') {
      spawnDoorOnConveyor(st, 1);
    }
  }

  const pinningPickDoor = (st.phase === 'PRE_PICK' || st.phase === 'APPROACH_PICK')
    && st.eoatDoorId == null;

  const beltDoors = st.hw.doorPool
    .filter((d) => d.status === 'belt')
    .sort((a, b) => b.pos.x - a.pos.x);

  const stockY = STOCK_DOOR_Y[st.side];
  const qStock = stockDoorQuat(st.side);
  let aheadX = Infinity;
  for (const belt of beltDoors) {
    const slot = belt.lane;
    const pickX = STOCK_BAY_X[slot];
    const maxAllowedX = aheadX - CONVEYOR_MIN_DOOR_GAP;

    if (!belt.clearing && pinningPickDoor && st.activeSlot === slot && st.beltDoorId[slot] === belt.id) {
      const x = Math.min(pickX, maxAllowedX);
      belt.pos.set(x, stockY, CONVEYOR_DOOR_Z);
      belt.quat.copy(qStock);
      belt.ready = Math.abs(x - pickX) <= CONVEYOR_PICK_TOL;
      belt.heldAtWindow = belt.ready;
      aheadX = x;
      continue;
    }

    if (!belt.clearing && belt.heldAtWindow) {
      const x = Math.min(pickX, maxAllowedX);
      belt.pos.set(x, stockY, CONVEYOR_DOOR_Z);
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

    belt.pos.set(x, stockY, CONVEYOR_DOOR_Z);
    belt.quat.copy(qStock);
    aheadX = x;
  }

  syncLaneFlags(st, 0);
  syncLaneFlags(st, 1);
}

function updateAllConveyors(dt) {
  for (const st of stations) {
    updateStationConveyor(st, dt);
  }
}

function ensureUpstreamBeltDoor(st, slot, { forceRespawnUpstream = false } = {}) {
  let belt = doorById(st.beltDoorId[slot]);
  if (!belt || belt.status !== 'belt' || belt.clearing) {
    belt = spawnDoorOnConveyor(st, slot, { forceNew: false });
  }
  if (belt && forceRespawnUpstream && (belt.heldAtWindow || belt.ready || belt.pos.x > CONVEYOR_UPSTREAM_SPAWN_X + 0.35)) {
    const otherActive = st.hw.doorPool.filter((d) => d.status === 'belt' && d.id !== belt.id);
    const minOtherX = otherActive.length ? Math.min(...otherActive.map((d) => d.pos.x)) : Infinity;
    if (minOtherX - CONVEYOR_UPSTREAM_SPAWN_X >= CONVEYOR_MIN_DOOR_GAP) {
      belt.heldAtWindow = false;
      belt.ready = false;
      belt.clearing = false;
      belt.pos.set(CONVEYOR_UPSTREAM_SPAWN_X, STOCK_DOOR_Y[st.side], CONVEYOR_DOOR_Z);
      syncLaneFlags(st, slot);
    }
  }
  return belt;
}

function updateCarBeltVisuals(dx) {
  state.carBeltTravel += dx;
  const uvShift = (state.carBeltTravel * CAR_BELT_UV_REPEAT_X) / CAR_BELT_LENGTH_M;
  carBeltScrollTexture.offset.x = ((-uvShift % 1) + 1) % 1;
  carBeltScrollTexture.needsUpdate = true;
  const dTheta = dx / carRollerRadius;
  for (const roller of carConveyorRollers) {
    roller.rotation.y += dTheta;
  }
}

function updateCarConveyor(dt) {
  setStationSignal(computeStationSignal());
  const waitCar = carByStatus('waiting');
  let beltDx = 0;
  if (waitCar) {
    const arrCar = carByStatus('arriving');
    const stCar = carByStatus('station');
    const aheadCar = arrCar || stCar;
    const maxAllowedX = Math.min(CAR_WAIT_X, aheadCar ? aheadCar.x - CAR_MIN_GAP : CAR_WAIT_X);
    if (waitCar.x < maxAllowedX) {
      const nextX = Math.min(waitCar.x + CAR_WAIT_SPEED * state.speedScale * dt, maxAllowedX);
      beltDx = Math.max(beltDx, nextX - waitCar.x);
      waitCar.x = nextX;
    }
  }
  if (state.carAdvance && state.carAdvance.stepDx > 0) {
    beltDx = Math.max(beltDx, state.carAdvance.stepDx);
    state.carAdvance.stepDx = 0;
  }
  updateCarBeltVisuals(beltDx);
}

function beginCarAdvance(nextSlot) {
  state.pendingPickSlot = nextSlot;
  const stCar = carByStatus('station');
  if (stCar) {
    stCar.status = 'departing';
    stCar.x = stCar.x + state.carXOffset;
    stCar.yOffset = state.carYOffset;
    stCar.fittedDoorIds = [
      stations[0].fittedDoorId ?? stCar.fittedDoorIds[0] ?? null,
      stations[1].fittedDoorId ?? stCar.fittedDoorIds[1] ?? null,
    ];
  }
  for (const st of stations) {
    st.fittedSlot = null;
    st.fittedDoorId = null;
    st.hingeEngaged = false;
    st.latchEngaged = false;
    st.fitVerified = false;
    st.segTraj = null;
    st.waitHoldTimer = 0;
  }
  state.swingAngle = 0;
  state.unlatched = false;
  state.biwDoneCounted = false;

  let arrCar = carByStatus('waiting');
  if (!arrCar) {
    arrCar = acquireCar(state.nextBiwSerial++, 'arriving', CAR_WAIT_X, 0);
  } else {
    arrCar.status = 'arriving';
  }
  const spawnX = Math.min(CAR_SPAWN_X, (arrCar ? arrCar.x : CAR_WAIT_X) - CAR_MIN_GAP);
  acquireCar(state.nextBiwSerial++, 'waiting', spawnX, 0);

  state.carAdvance = {
    stage: 'depart',
    t: 0,
    dur: Math.max(1.0, 1.25 / state.speedScale),
    departStartX: stCar ? stCar.x : 0,
    arriveStartX: arrCar ? arrCar.x : CAR_WAIT_X,
    stepDx: 0,
  };
  state.linePhase = 'DEPART_CAR';
  setStationSignal('green');
  const nextLabel = `BIW-${String(arrCar?.serial ?? state.biwSerial + 1).padStart(2, '0')}`;
  for (const st of stations) {
    st.phase = 'DEPART_CAR';
    st.detail = `GREEN SIGNAL — BIW-${String(state.biwSerial).padStart(2, '0')} (R+L doors) departing; ${nextLabel} advancing.`;
  }
}

function updateCarAdvance(dt) {
  if (!state.carAdvance) return;
  const adv = state.carAdvance;
  adv.t += dt;
  const u = Math.min(1, adv.t / adv.dur);
  const ease = 0.5 * (1 - Math.cos(Math.PI * u));
  const next = state.pendingPickSlot ?? state.stockSlot;
  const depCar = carByStatus('departing');
  const arrCar = carByStatus('arriving');
  const prevArrX = arrCar ? arrCar.x : 0;

  if (adv.stage === 'depart') {
    state.linePhase = 'DEPART_CAR';
    if (depCar) depCar.x = THREE.MathUtils.lerp(adv.departStartX, 1.65, ease);
    if (arrCar) arrCar.x = THREE.MathUtils.lerp(adv.arriveStartX, -1.25, ease);
    state.carLineX = arrCar ? arrCar.x : 0;
    adv.stepDx = Math.max(0, (arrCar ? arrCar.x : 0) - prevArrX);
    if (u >= 1) {
      adv.stage = 'clear';
      adv.t = 0;
      adv.dur = Math.max(0.45, 0.55 / state.speedScale);
      state.linePhase = 'CLEAR_STATION';
      for (const st of stations) {
        st.phase = 'CLEAR_STATION';
        if (state.feedMode === 'conveyor') {
          let belt = doorById(st.beltDoorId[next]);
          if (!belt || belt.status !== 'belt' || belt.clearing) {
            belt = spawnDoorOnConveyor(st, next);
          }
          st.detail = `CLEAR — green signal; ${st.shortLabel} door #${belt?.id ?? '?'} staged for next BIW.`;
        } else {
          placeDoorOnRack(st, next);
          st.detail = `CLEAR — green signal; ${st.shortLabel} Bay ${next} door staged in rack.`;
        }
      }
    }
  } else if (adv.stage === 'clear') {
    state.linePhase = 'CLEAR_STATION';
    if (depCar) depCar.x = THREE.MathUtils.lerp(1.65, 2.40, ease);
    if (arrCar) arrCar.x = THREE.MathUtils.lerp(-1.25, -0.80, ease);
    state.carLineX = arrCar ? arrCar.x : 0;
    adv.stepDx = Math.max(0, (arrCar ? arrCar.x : 0) - prevArrX);
    if (u >= 1) {
      if (arrCar) state.biwSerial = arrCar.serial;
      adv.stage = 'arrive';
      adv.t = 0;
      adv.dur = Math.max(1.0, 1.25 / state.speedScale);
      state.linePhase = 'ARRIVE_BIW';
      for (const st of stations) {
        st.phase = 'ARRIVE_BIW';
        st.detail = `ARRIVE — BIW-${String(state.biwSerial).padStart(2, '0')} docking at station; next BIW holding at gate.`;
      }
    }
  } else if (adv.stage === 'arrive') {
    state.linePhase = 'ARRIVE_BIW';
    if (depCar) depCar.x = THREE.MathUtils.lerp(2.40, CAR_LINE_DEPART_X, ease);
    if (arrCar) {
      arrCar.x = THREE.MathUtils.lerp(-0.80, 0.0, ease);
      arrCar.yOffset = THREE.MathUtils.lerp(0.0, state.carYOffset, ease);
      state.carLineX = arrCar.x;
    }
    adv.stepDx = Math.max(0, (arrCar ? arrCar.x : 0) - prevArrX);
    if (u >= 1) {
      if (depCar) releaseCarToPool(depCar);
      if (arrCar) {
        arrCar.status = 'station';
        arrCar.x = 0.0;
        arrCar.yOffset = state.carYOffset;
        state.biwSerial = arrCar.serial;
      }
      state.carLineX = 0;
      state.carAdvance = null;
      state.linePhase = null;
      const slot = state.pendingPickSlot ?? state.stockSlot;
      state.pendingPickSlot = null;
      setStationSignal('red');
      for (const st of stations) {
        st.phase = 'IDLE';
        st.detail = `BIW-${String(state.biwSerial).padStart(2, '0')} seated (RED signal — next BIW waiting at gate).`;
      }
      if (state.autoLoop || state.feedMode === 'conveyor') {
        startAllStations(slot);
      } else {
        state.dwellTimer = 0;
      }
    }
  }
}

function resetStation(st) {
  st.q = HOME_Q.slice();
  st.qPrev = HOME_Q.slice();
  st.clampNorm = 0;
  st.phase = 'IDLE';
  st.detail = state.feedMode === 'conveyor'
    ? 'Conveyor mode — doors ride both belts; robots fit left & right sides.'
    : 'Ready to pick doors from both stock racks.';
  st.vacuumOn = false;
  st.clampClosed = false;
  st.hingeEngaged = false;
  st.latchEngaged = false;
  st.fitVerified = false;
  st.cycleTime = 0.0;
  st.segTraj = null;
  st.fittedSlot = null;
  st.waitHoldTimer = 0;
  st.beltTravel = 0;
  st.eoatDoorId = null;
  st.fittedDoorId = null;
  clearStationDoorsToPool(st);
  if (state.feedMode === 'conveyor') {
    spawnDoorOnConveyor(st, 1, { spawnX: CONVEYOR_SPAWN_X[1] });
    if (state.stockSlot === 0) {
      spawnDoorOnConveyor(st, 0, { spawnX: CONVEYOR_SPAWN_X[0] });
    }
  } else {
    placeDoorOnRack(st, 0);
    placeDoorOnRack(st, 1);
  }
}

function resetCell(keepCompleted = true) {
  const prevCount = state.completedCycles;
  state.unlatched = false;
  state.swingAngle = 0.0;
  state.carLineX = 0;
  state.carAdvance = null;
  state.linePhase = null;
  state.pendingPickSlot = null;
  state.carBeltTravel = 0;
  state.biwDoneCounted = false;
  state.dwellTimer = state.autoLoop ? 0.6 : 0.0;
  state.completedCycles = keepCompleted ? prevCount : 0;

  for (const car of carPool) {
    car.fittedDoorIds = [null, null];
    releaseCarToPool(car);
  }
  state.biwSerial = 1;
  state.nextBiwSerial = 3;
  acquireCar(1, 'station', 0.0, state.carYOffset);
  acquireCar(2, 'waiting', -2.85, 0.0);
  setStationSignal('red');
  updateCarBeltVisuals(0);

  for (const st of stations) {
    resetStation(st);
  }
  syncDoorMeshes();
}

function makeCartesianLine(qStart, pStart, pEnd, xDir, zDir, steps = 20, railPref = null, side = 0) {
  const pts = [qStart.slice()];
  let qc = qStart.slice();
  for (let i = 1; i <= steps; i++) {
    const a = i / steps;
    const p = new THREE.Vector3().lerpVectors(pStart, pEnd, a);
    qc = solveIK(p, xDir, zDir, qc, railPref, side);
    pts.push(qc.slice());
  }
  return pts;
}

function startStationCycle(st, slot) {
  if (st.fittedSlot !== null || state.linePhase) return;
  st.activeSlot = slot;
  st.vacuumOn = false;
  st.clampClosed = false;
  st.hingeEngaged = false;
  st.latchEngaged = false;
  st.fitVerified = false;
  st.cycleTime = 0.0;
  st.segTraj = null;

  if (state.feedMode === 'conveyor') {
    ensureUpstreamBeltDoor(st, slot);
    const belt = doorById(st.beltDoorId[slot]);
    const x = belt ? belt.pos.x : CONVEYOR_UPSTREAM_SPAWN_X;
    const dist = Math.max(0, STOCK_BAY_X[slot] - x);
    const eta = beltVelocity() > 1e-6 ? dist / beltVelocity() : 0;
    st.phase = 'WAIT_CONVEYOR';
    st.waitHoldTimer = isDoorReady(st, slot) ? Math.max(0.55, 0.85 / state.speedScale) : 0;
    st.detail = isDoorReady(st, slot)
      ? `WAIT — ${st.shortLabel} Bay ${slot} door #${belt?.id ?? '?'} held at window on BIW-${String(state.biwSerial).padStart(2, '0')}.`
      : `WAIT — ${st.shortLabel} Bay ${slot} door #${belt?.id ?? '?'} riding belt ${beltVelocity().toFixed(2)} m/s · ~${eta.toFixed(1)} s.`;
    return;
  }
  enterPrePick(st);
}

function startAllStations(slot) {
  if (allStationsFitted()) {
    beginCarAdvance(slot);
    return;
  }
  if (state.linePhase) return;
  state.unlatched = false;
  state.swingAngle = 0.0;
  state.biwDoneCounted = false;
  for (const st of stations) {
    if (st.fittedSlot === null) {
      startStationCycle(st, slot);
    }
  }
}

function getStockPickup(st, slot) {
  const bx = STOCK_BAY_X[slot];
  const z = state.feedMode === 'conveyor' ? CONVEYOR_DOOR_Z : STOCK_DOOR_Z;
  const dirToStockY = st.side === 0 ? -1 : 1;
  return {
    pos: new THREE.Vector3(bx, STOCK_DOOR_Y[st.side] - dirToStockY * 0.030, z),
    xDir: new THREE.Vector3(0, dirToStockY, 0),
    zDir: new THREE.Vector3(0, 0, 1),
  };
}

function getCarTarget(side = 0) {
  return new THREE.Vector3(carWorldX(), CAR_BASE_Y + state.carYOffset + CAR_DOOR_REL_Y[side], CAR_DOOR_Z);
}

function scheduleSeg(st, pts, dur, phase, detail) {
  st.segTraj = pts;
  st.segDuration = Math.max(0.25, dur / state.speedScale);
  st.segElapsed = 0.0;
  st.phase = phase;
  st.detail = detail;
}

function enterPrePick(st) {
  const pu = getStockPickup(st, st.activeSlot);
  const prePos = pu.pos.clone().addScaledVector(pu.xDir, -0.18);
  const qSeed = st.q.slice();
  qSeed[0] = pu.pos.x;
  qSeed[1] = st.side === 0 ? -Math.PI / 2 : Math.PI / 2;
  const qPre = solveIK(prePos, pu.xDir, pu.zDir, qSeed, pu.pos.x, st.side);
  scheduleSeg(st, [st.q.slice(), qPre], 1.15, 'PRE_PICK', `${st.shortLabel}: Moving to pre-pick standoff in front of Bay ${st.activeSlot}.`);
}

function enterApproachPick(st) {
  const pu = getStockPickup(st, st.activeSlot);
  const fk = forwardKinematics(st.q, st.side);
  const pts = makeCartesianLine(st.q, fk.pos, pu.pos, pu.xDir, pu.zDir, 16, pu.pos.x, st.side);
  scheduleSeg(st, pts, 0.75, 'APPROACH_PICK', `${st.shortLabel}: Linear approach to door ${st.activeSlot} pickup pad.`);
}

function findDoorAtPickWindow(st, slot) {
  const pickX = STOCK_BAY_X[slot];
  const head = doorById(st.beltDoorId[slot]);
  if (head && (head.status === 'belt' || head.status === 'rack') && !head.clearing) return head;
  const atWindow = st.hw.doorPool.find((d) => (
    d.lane === slot
    && (d.status === 'belt' || d.status === 'rack')
    && !d.clearing
    && (d.ready || d.heldAtWindow || Math.abs(d.pos.x - pickX) <= CONVEYOR_PICK_TOL * 3)
  ));
  if (atWindow) return atWindow;
  const laneBelts = st.hw.doorPool.filter((d) => d.lane === slot && (d.status === 'belt' || d.status === 'rack') && !d.clearing);
  if (!laneBelts.length) return null;
  laneBelts.sort((a, b) => Math.abs(a.pos.x - pickX) - Math.abs(b.pos.x - pickX));
  return laneBelts[0];
}

function attachDoorMeshToEoat(st, door) {
  applyJoints(st.hw, st.q);
  st.hw.eoatGrp.updateMatrixWorld(true);
  if (door.mesh.parent !== worldRoot) {
    worldRoot.attach(door.mesh);
  }
  door.mesh.position.copy(door.pos);
  door.mesh.quaternion.copy(door.quat);
  door.mesh.updateMatrixWorld(true);
  st.hw.eoatGrp.attach(door.mesh);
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

function enterGrasp(st) {
  st.phase = 'GRASP';
  st.clampClosed = true;
  const slot = st.activeSlot;

  let picked = findDoorAtPickWindow(st, slot);
  if (!picked && state.feedMode === 'conveyor') {
    picked = spawnDoorOnConveyor(st, slot);
    if (picked) {
      picked.pos.set(STOCK_BAY_X[slot], STOCK_DOOR_Y[st.side], CONVEYOR_DOOR_Z);
      picked.heldAtWindow = true;
      picked.ready = true;
    }
  }
  if (!picked) {
    st.vacuumOn = false;
    st.clampClosed = false;
    st.detail = `${st.shortLabel}: Grasp failed — no door at Bay ${slot} window.`;
    st.segTraj = null;
    st.dwellTimer = 0.2;
    return;
  }

  picked.status = 'eoat';
  picked.heldAtWindow = false;
  picked.ready = false;
  st.eoatDoorId = picked.id;
  if (st.beltDoorId[slot] === picked.id) st.beltDoorId[slot] = null;
  st.doorOnBelt[slot] = false;
  st.doorReady[slot] = false;
  st.doorHeldAtWindow[slot] = false;
  st.vacuumOn = true;

  attachDoorMeshToEoat(st, picked);
  st.doorPos[slot].copy(picked.pos);
  st.doorQuat[slot].copy(picked.quat);

  if (state.feedMode === 'conveyor') {
    const next = spawnDoorOnConveyor(st, slot);
    st.detail = `${st.shortLabel}: Vacuum ON — grasped #${picked.id}. Next #${next?.id ?? '?'} upstream.`;
  } else {
    st.detail = `${st.shortLabel}: Vacuum ON + clamp locked on door #${picked.id}.`;
  }
  st.segTraj = null;
  st.dwellTimer = 0.35 / state.speedScale;
}

function enterLift(st) {
  const fk = forwardKinematics(st.q, st.side);
  const xDir = new THREE.Vector3(0, st.side === 0 ? -1 : 1, 0);
  const zDir = new THREE.Vector3(0, 0, 1);
  const pts = makeCartesianLine(st.q, fk.pos, fk.pos.clone().add(new THREE.Vector3(0, 0, 0.075)), xDir, zDir, 14, fk.pos.x, st.side);
  scheduleSeg(st, pts, 0.65, 'LIFT_FROM_STOCK', `${st.shortLabel}: Lifting door ${st.activeSlot} +7.5 cm clear of feed.`);
}

function enterRetractStock(st) {
  const fk = forwardKinematics(st.q, st.side);
  const dirToStockY = st.side === 0 ? -1 : 1;
  const xDir = new THREE.Vector3(0, dirToStockY, 0);
  const zDir = new THREE.Vector3(0, 0, 1);
  const retractY = -dirToStockY * 0.25;
  const pts = makeCartesianLine(st.q, fk.pos, fk.pos.clone().add(new THREE.Vector3(0, retractY, 0)), xDir, zDir, 16, fk.pos.x, st.side);
  scheduleSeg(st, pts, 0.75, 'RETRACT_FROM_STOCK', `${st.shortLabel}: Retracting carried door clear of stock feed.`);
}

function enterSwingToCar(st) {
  const fk = forwardKinematics(st.q, st.side);
  const carT = getCarTarget(st.side);
  const inwardY = st.side === 0 ? 1 : -1;
  const preFit = carT.clone().add(new THREE.Vector3(0, -inwardY * (0.030 + 0.16), 0.025));
  const pts = [st.q.slice()];
  let qc = st.q.slice();
  const N = 34;
  const robotY = ROBOT_Y[st.side];
  for (let i = 1; i <= N; i++) {
    const s = i / N;
    const theta = st.side === 0
      ? -0.5 * Math.PI + s * Math.PI
      : 0.5 * Math.PI - s * Math.PI;
    const rArc = 0.34;
    const railX = THREE.MathUtils.clamp((1 - s) * fk.pos.x + s * preFit.x, -0.52, 0.52);
    const px = (1 - s) * fk.pos.x + s * preFit.x + rArc * Math.cos(theta) * Math.sin(Math.PI * s);
    let py = (1 - s) * fk.pos.y + s * preFit.y;
    if (Math.abs(Math.sin(Math.PI * s)) > 0.2) {
      py = (robotY + rArc * Math.sin(theta)) * Math.sin(Math.PI * s) + (1 - Math.sin(Math.PI * s)) * py;
    }
    const pz = (1 - s) * fk.pos.z + s * preFit.z + 0.05 * Math.sin(Math.PI * s);
    const xDir = new THREE.Vector3(Math.cos(theta), Math.sin(theta), 0);
    const zDir = new THREE.Vector3(0, 0, 1);
    const qSeed = qc.slice();
    qSeed[1] = theta;
    qc = solveIK(new THREE.Vector3(px, py, pz), xDir, zDir, qSeed, railX, st.side);
    pts.push(qc.slice());
  }
  scheduleSeg(st, pts, 1.75, 'SWING_TO_CAR', `${st.shortLabel}: Rotating 180 deg toward BIW door aperture.`);
}

function enterPreFitAlign(st) {
  const fk = forwardKinematics(st.q, st.side);
  const carT = getCarTarget(st.side);
  const inwardY = st.side === 0 ? 1 : -1;
  const target = carT.clone().add(new THREE.Vector3(0, -inwardY * (0.030 + 0.14), 0.022));
  const pts = makeCartesianLine(st.q, fk.pos, target, new THREE.Vector3(0, inwardY, 0), new THREE.Vector3(0, 0, 1), 16, carT.x, st.side);
  scheduleSeg(st, pts, 0.65, 'PRE_FIT_ALIGN', `${st.shortLabel}: Aligning door parallel to BIW A/B pillars.`);
}

function enterInsertDoor(st) {
  const fk = forwardKinematics(st.q, st.side);
  const carT = getCarTarget(st.side);
  const inwardY = st.side === 0 ? 1 : -1;
  const target = carT.clone().add(new THREE.Vector3(0, -inwardY * 0.030, 0.020));
  const pts = makeCartesianLine(st.q, fk.pos, target, new THREE.Vector3(0, inwardY, 0), new THREE.Vector3(0, 0, 1), 20, carT.x, st.side);
  scheduleSeg(st, pts, 0.85, 'INSERT_DOOR', `${st.shortLabel}: Inserting door into BIW aperture above hinge cradles.`);
}

function enterSeatAndLatch(st) {
  const fk = forwardKinematics(st.q, st.side);
  const carT = getCarTarget(st.side);
  const inwardY = st.side === 0 ? 1 : -1;
  const target = carT.clone().add(new THREE.Vector3(0, -inwardY * 0.030, 0.0));
  const pts = makeCartesianLine(st.q, fk.pos, target, new THREE.Vector3(0, inwardY, 0), new THREE.Vector3(0, 0, 1), 16, carT.x, st.side);
  scheduleSeg(st, pts, 0.70, 'SEAT_AND_LATCH', `${st.shortLabel}: Lowering door -2.0 cm onto hinges & B-pillar latch.`);
}

function enterReleaseAndRetract(st) {
  st.hingeEngaged = true;
  st.latchEngaged = true;
  st.fittedSlot = st.activeSlot;
  st.vacuumOn = false;
  st.clampClosed = false;
  const carried = doorById(st.eoatDoorId);
  if (carried) {
    detachDoorMeshToWorld(carried);
    carried.status = 'fitted';
    st.fittedDoorId = carried.id;
    const stCar = carByStatus('station');
    if (stCar) stCar.fittedDoorIds[st.side] = carried.id;
    const carT = getCarTarget(st.side);
    carried.pos.set(carT.x, carT.y, carT.z);
    carried.quat.setFromAxisAngle(new THREE.Vector3(0, 0, 1), st.side === 0 ? 0 : Math.PI);
    st.doorPos[st.activeSlot].copy(carried.pos);
    st.doorQuat[st.activeSlot].copy(carried.quat);
  }
  st.eoatDoorId = null;
  const fk = forwardKinematics(st.q, st.side);
  const inwardY = st.side === 0 ? 1 : -1;
  const target = fk.pos.clone().add(new THREE.Vector3(0, -inwardY * 0.22, 0));
  const pts = makeCartesianLine(st.q, fk.pos, target, new THREE.Vector3(0, inwardY, 0), new THREE.Vector3(0, 0, 1), 16, fk.pos.x, st.side);
  scheduleSeg(st, pts, 0.75, 'RELEASE_AND_RETRACT', `${st.shortLabel}: Vacuum OFF, retracting EOAT clear of fitted door.`);
}

function enterReturnHome(st) {
  const qMid = HOME_Q.slice();
  qMid[0] = st.q[0];
  scheduleSeg(st, [st.q.slice(), qMid, HOME_Q.slice()], 1.15, 'RETURN_HOME', `${st.shortLabel}: Returning arm to home posture.`);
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
  for (const st of stations) {
    const eoat = doorById(st.eoatDoorId);
    if (st.vacuumOn && eoat) {
      if (eoat.mesh.parent !== st.hw.eoatGrp) {
        const fk = forwardKinematics(st.q, st.side);
        const RzNeg90 = new THREE.Matrix4().makeRotationZ(-Math.PI / 2);
        const Rdoor = new THREE.Matrix4().multiplyMatrices(fk.R_ee, RzNeg90);
        eoat.quat.setFromRotationMatrix(Rdoor);
        const offset = fk.xAxis.clone().multiplyScalar(0.030);
        eoat.pos.copy(fk.pos).add(offset);
        attachDoorMeshToEoat(st, eoat);
      } else {
        const fk = forwardKinematics(st.q, st.side);
        const RzNeg90 = new THREE.Matrix4().makeRotationZ(-Math.PI / 2);
        const Rdoor = new THREE.Matrix4().multiplyMatrices(fk.R_ee, RzNeg90);
        eoat.quat.setFromRotationMatrix(Rdoor);
        const offset = fk.xAxis.clone().multiplyScalar(0.030);
        eoat.pos.copy(fk.pos).add(offset);
      }
      st.doorPos[eoat.lane].copy(eoat.pos);
      st.doorQuat[eoat.lane].copy(eoat.quat);
    }
  }

  const targetAngle = state.unlatched ? 0.82 : 0.0;
  state.swingAngle += (targetAngle - state.swingAngle) * 0.10;

  for (const car of carPool) {
    if (car.status !== 'station' && car.status !== 'departing') continue;
    const isStation = car.status === 'station';
    const carX = isStation ? car.x + state.carXOffset : car.x;
    const baseY = isStation ? CAR_BASE_Y + state.carYOffset : CAR_BASE_Y + car.yOffset;
    for (let side = 0; side < 2; side++) {
      const doorId = car.fittedDoorIds[side];
      if (doorId == null) continue;
      const fitted = doorById(doorId);
      if (!fitted) continue;
      if (fitted.mesh.parent !== worldRoot) worldRoot.attach(fitted.mesh);
      const carY = baseY + CAR_DOOR_REL_Y[side];
      // Outward swing around front A-pillar hinge (+0.252): +angle on -Y side, -angle on +Y side.
      const swing = isStation ? (side === 0 ? state.swingAngle : -state.swingAngle) : 0.0;
      const pivot = new THREE.Vector3(carX + 0.252, carY, CAR_DOOR_Z);
      const rel = new THREE.Vector3(-0.252, 0, 0).applyAxisAngle(new THREE.Vector3(0, 0, 1), swing);
      fitted.pos.copy(pivot).add(rel);
      fitted.quat.setFromAxisAngle(new THREE.Vector3(0, 0, 1), (side === 0 ? 0 : Math.PI) + swing);
      if (isStation) {
        stations[side].doorPos[fitted.lane].copy(fitted.pos);
        stations[side].doorQuat[fitted.lane].copy(fitted.quat);
      }
    }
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
  stationSignalPill: document.getElementById('station-signal-pill'),
  stationSignalText: document.getElementById('station-signal-text'),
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

function isWaitingConveyor() {
  return stations.some((st) => st.phase === 'WAIT_CONVEYOR');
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
  const st0 = stations[0];
  const st1 = stations[1];
  const e0 = doorById(st0.eoatDoorId);
  const e1 = doorById(st1.eoatDoorId);
  if ((e0 && e0.lane === slot) || (e1 && e1.lane === slot)) {
    const ids = [e0 && e0.lane === slot ? `R#${e0.id}` : null, e1 && e1.lane === slot ? `L#${e1.id}` : null].filter(Boolean);
    return { text: `On EOAT (${ids.join('·')})`, cls: 'bay-carried' };
  }
  if ((st0.fittedSlot === slot && doorById(st0.fittedDoorId)) || (st1.fittedSlot === slot && doorById(st1.fittedDoorId))) {
    const ids = [
      st0.fittedSlot === slot && st0.fittedDoorId != null ? `R#${st0.fittedDoorId}` : null,
      st1.fittedSlot === slot && st1.fittedDoorId != null ? `L#${st1.fittedDoorId}` : null,
    ].filter(Boolean);
    return {
      text: state.unlatched ? `Unlatched (${ids.join('·')})` : `Fitted (${ids.join('·')})`,
      cls: state.unlatched ? 'bay-unlatched' : 'bay-fitted',
    };
  }
  if (state.feedMode === 'conveyor') {
    const belt0 = doorById(st0.beltDoorId[slot]);
    const belt1 = doorById(st1.beltDoorId[slot]);
    if (belt0?.ready && belt1?.ready) return { text: `At window (#${belt0.id}·#${belt1.id})`, cls: 'bay-fitted' };
    if (belt0?.ready || belt1?.ready) {
      const b = belt0?.ready ? belt0 : belt1;
      return { text: `At window (#${b.id})`, cls: 'bay-fitted' };
    }
    if (belt0 || belt1) {
      const b = belt0 || belt1;
      return { text: `On belt (#${b.id})`, cls: 'bay-carried' };
    }
    const clearingDoor = allDoorPools().find((d) => d.lane === slot && d.status === 'belt' && d.clearing);
    if (clearingDoor) return { text: `Clearing (#${clearingDoor.id})`, cls: 'bay-carried' };
    if (slot === 0 && effectiveConveyorSlot(st0) === 1) return { text: 'Standby (Bay 1 feed)', cls: 'bay-stock' };
    return { text: 'Queued…', cls: 'bay-stock' };
  }
  return { text: 'In rack', cls: 'bay-stock' };
}

function conveyorStatusText() {
  if (state.feedMode !== 'conveyor') return 'Rack feed (R+L stations)';
  const biw = `BIW-${String(state.biwSerial).padStart(2, '0')}`;
  const phase = cellPhase();
  if (phase === 'DEPART_CAR') return `Car + Door belts running · ${biw} (R+L) departing (+X)`;
  if (phase === 'CLEAR_STATION') return `Car + Door belts running · staging next BIW & doors`;
  if (phase === 'ARRIVE_BIW') return `Car + Door belts running · ${biw} docking`;
  const slot = state.stockSlot;
  const v = beltVelocity();
  const st = primaryStation();
  const eoat = doorById(st.eoatDoorId);
  const belt = doorById(st.beltDoorId[slot]);
  if (eoat && eoat.lane === slot && belt) {
    const dist = Math.max(0, STOCK_BAY_X[slot] - belt.pos.x);
    const eta = v > 1e-6 ? dist / v : 0;
    return `${biw} · R+L belts · EOAT #${eoat.id} · next #${belt.id} (${eta.toFixed(1)} s)`;
  }
  if (eoat && eoat.lane === slot) return `${biw} · R+L belts · #${eoat.id} on EOAT`;
  if (belt?.heldAtWindow || belt?.ready) {
    return `${biw} · R+L belts · Bay ${slot} held at windows`;
  }
  if (belt) {
    const dist = Math.max(0, STOCK_BAY_X[slot] - belt.pos.x);
    const eta = v > 1e-6 ? dist / v : 0;
    return `${biw} · R+L belts · Bay ${slot} riding · ${v.toFixed(2)} m/s · ${eta.toFixed(1)} s`;
  }
  return `${biw} · Dual conveyors ready · ${state.beltSpeed.toFixed(2)} m/s`;
}

function updateOperatorGuide() {
  const phase = cellPhase();
  const st = primaryStation();
  const guide = PHASE_GUIDE[phase] || { now: phase, next: '—' };
  ui.opsNow.textContent = guide.now;
  let nextText = guide.next;
  if (allStationsDone() && state.autoLoop) {
    nextText = `Auto-Demo will DEPART BIW-${String(state.biwSerial).padStart(2, '0')} (R+L) then advance queued body`;
  } else if (phase === 'IDLE' && state.autoLoop) {
    nextText = `Auto-Demo arming Bay ${state.stockSlot} (R+L) on BIW-${String(state.biwSerial).padStart(2, '0')}…`;
  } else if (phase === 'DEPART_CAR') {
    nextText = 'Fitted BIW departs +X; queued BIW rolls into station';
  } else if (phase === 'CLEAR_STATION') {
    nextText = `Empty BIW-${String(state.biwSerial + 1).padStart(2, '0')} advances to station`;
  } else if (phase === 'ARRIVE_BIW') {
    nextText = `Wait for Bay ${state.pendingPickSlot ?? state.stockSlot} doors (R+L) at pick windows`;
  }
  ui.opsNext.textContent = nextText;

  const blocks = [];
  if (isWaitingConveyor()) {
    const belt = doorById(st.beltDoorId[st.activeSlot]);
    if (belt?.ready) {
      blocks.push(`Door #${belt.id} held at pick window — starting approach shortly`);
    } else {
      const dist = Math.max(0, STOCK_BAY_X[st.activeSlot] - st.doorPos[st.activeSlot].x);
      const eta = beltVelocity() > 1e-6 ? dist / beltVelocity() : 0;
      blocks.push(`Doors approaching pick windows — Bay ${state.stockSlot} (~${eta.toFixed(1)} s, v=${beltVelocity().toFixed(2)} m/s)`);
    }
  }
  if (state.linePhase) {
    blocks.push('BIW conveyor advancing — fitted BIW leaves, queued BIW enters station');
  }
  if (isCycleBusy() && phase !== 'HOMING' && !isWaitingConveyor() && !state.linePhase) {
    blocks.push('Pick & Fit restart requires confirm — cycle already running');
  }
  if (!anyStationFitted()) {
    blocks.push('Latch locked until doors are fitted on the car');
  } else if (!(isIdleLike() || phase === 'HOMING')) {
    blocks.push('Latch locked while a pick-and-fit cycle is active');
  }
  if (isCycleBusy() && phase !== 'HOMING') {
    blocks.push('Stock / feed controls locked while the FSM owns the cycle');
  }
  if (phase === 'HOMING') {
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
    ui.controlBlockHint.textContent = anyStationFitted()
      ? 'Doors fitted on both sides — Unlatch swings R+L doors on A-pillar hinges.'
      : state.feedMode === 'conveyor'
        ? 'Conveyor feed: doors ride both belts; Pick & Fit waits until ready.'
        : 'Select a stock bay, then Pick & Fit to fit both sides simultaneously.';
  }

  if (ui.conveyorStatus) {
    ui.conveyorStatus.textContent = conveyorStatusText();
  }
  if (ui.stationSignalPill && ui.stationSignalText) {
    const sig = state.stationSignal;
    const waitCar = carByStatus('waiting');
    const arrCar = carByStatus('arriving');
    const waitLabel = waitCar ? `BIW-${String(waitCar.serial).padStart(2, '0')}` : 'Next BIW';
    const advLabel = arrCar ? `BIW-${String(arrCar.serial).padStart(2, '0')}` : waitLabel;
    ui.stationSignalPill.textContent = sig.toUpperCase();
    ui.stationSignalPill.className = `signal-pill signal-${sig}`;
    if (sig === 'green') {
      ui.stationSignalText.textContent = arrCar
        ? `R+L doors fitted — ${advLabel} advancing into station`
        : `R+L doors fitted — ${waitLabel} cleared to advance`;
    } else if (sig === 'amber') {
      ui.stationSignalText.textContent = state.linePhase === 'ARRIVE_BIW'
        ? `BIW-${String(state.biwSerial).padStart(2, '0')} docking — ${waitLabel} queuing`
        : `Verifying R+L fit — ${waitLabel} holding at gate`;
    } else {
      ui.stationSignalText.textContent = `${waitLabel} waiting at gate until R+L doors fitted`;
    }
  }

  stepperItems.forEach((li) => {
    if (li.dataset.phase === 'WAIT_CONVEYOR' || isLineFeedPhase(li.dataset.phase)) {
      li.hidden = state.feedMode !== 'conveyor';
    }
  });

  const stepIdx = cycleStepIndex(phase);
  const total = CYCLE_STEPS.length;
  let displayStep = 0;
  let pct = 0;
  if (phase === 'IDLE' || phase === 'HOMING') {
    displayStep = 0;
    pct = 0;
  } else if (stepIdx >= 0) {
    displayStep = stepIdx + 1;
    pct = Math.round(((stepIdx + 1) / total) * 100);
  }
  ui.progressLabel.textContent = phase === 'HOMING'
    ? 'Homing…'
    : `Step ${displayStep} / ${total}`;
  ui.progressPct.textContent = `${pct}%`;
  ui.progressBar.setAttribute('aria-valuenow', String(pct));
  ui.progressFill.style.width = `${pct}%`;

  stepperItems.forEach((li, i) => {
    li.classList.remove('is-done', 'is-active', 'is-todo');
    if (phase === 'IDLE' || phase === 'HOMING') {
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

  const anyVac = stations.some((s) => s.vacuumOn);
  const anyClamp = stations.some((s) => s.clampClosed);
  ui.eoatVac.textContent = anyVac ? 'ON (R+L)' : 'OFF';
  ui.eoatVac.className = `eoat-pill ${anyVac ? 'eoat-on' : 'eoat-off'}`;
  ui.eoatClamp.textContent = anyClamp ? 'CLOSED' : 'OPEN';
  ui.eoatClamp.className = `eoat-pill ${anyClamp ? 'eoat-on' : 'eoat-off'}`;
  if (anyVac) {
    const carried = stations
      .filter((s) => s.vacuumOn && s.eoatDoorId != null)
      .map((s) => `${s.shortLabel}#${s.eoatDoorId}`);
    ui.eoatPayload.textContent = `${carried.join(' + ')} (${(carried.length * DOOR_MASS_KG).toFixed(1)} kg)`;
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
  const waitCar = carByStatus('waiting');
  const waitTag = waitCar ? ` · Q: BIW-${String(waitCar.serial).padStart(2, '0')}` : '';
  const rFitted = stations[0].fittedSlot !== null;
  const lFitted = stations[1].fittedSlot !== null;
  if (!rFitted && !lFitted) {
    ui.carFitState.textContent = state.linePhase
      ? `${biwLabel} · advancing${waitTag}`
      : `${biwLabel} · empty${waitTag}`;
    ui.carFitCard.className = 'bay-card bay-card-car bay-stock';
  } else if (rFitted && lFitted) {
    ui.carFitState.textContent = state.unlatched
      ? `${biwLabel} · R+L swinging${waitTag}`
      : `${biwLabel} · R+L latched${waitTag}`;
    ui.carFitCard.className = `bay-card bay-card-car ${state.unlatched ? 'bay-unlatched' : 'bay-fitted'}`;
  } else {
    ui.carFitState.textContent = `${biwLabel} · ${rFitted ? 'R' : 'L'} fitted${waitTag}`;
    ui.carFitCard.className = 'bay-card bay-card-car bay-carried';
  }
}

function syncControlInteractivity() {
  const phase = cellPhase();
  const busy = isCycleBusy();
  const carrying = isCarryingDoor();
  const canLatch = anyStationFitted() && (isIdleLike() || phase === 'HOMING');
  const canAbort = busy || carrying || anyStationFitted();

  ui.btnPickFit.classList.toggle('is-busy', busy && phase !== 'HOMING');
  ui.btnPickFit.setAttribute('aria-busy', busy && phase !== 'HOMING' ? 'true' : 'false');
  ui.btnPickFit.textContent = busy && phase !== 'HOMING' ? 'Restart…' : 'Pick & Fit';

  ui.btnHome.classList.toggle('is-busy', phase === 'HOMING');
  ui.btnHome.disabled = phase === 'HOMING' || Boolean(state.linePhase);
  ui.btnHome.title = carrying
    ? 'Home while carrying will release doors mid-air — use Abort instead (H)'
    : state.linePhase
      ? 'Robots already at home during BIW line transfer'
      : phase === 'HOMING'
        ? 'Already homing'
        : 'Return arms to home posture (H)';

  ui.btnAbort.disabled = !canAbort;
  ui.btnAbort.title = canAbort
    ? 'Abort: stop auto-demo, restore doors to stock, idle arms (Esc)'
    : 'Nothing to abort — cell already idle with empty car fit';

  ui.btnLatch.disabled = !canLatch;
  ui.btnLatch.setAttribute('aria-pressed', state.unlatched ? 'true' : 'false');
  ui.btnLatch.textContent = !canLatch ? 'Latch' : (state.unlatched ? 'Latch' : 'Unlatch');
  ui.btnLatch.title = canLatch
    ? (state.unlatched ? 'Latch R+L doors shut (L)' : 'Unlatch fitted R+L doors to swing on hinges (L)')
    : !anyStationFitted()
      ? 'Blocked: no fitted doors on the car yet'
      : 'Blocked: wait until the cycle reaches Done/Idle';

  ui.stockSlot.disabled = busy && phase !== 'HOMING';
  if (ui.feedMode) ui.feedMode.disabled = false;
  for (const btn of [ui.feedBtnRack, ui.feedBtnConveyor, ui.feedBtnRackTop, ui.feedBtnConveyorTop]) {
    if (btn) btn.disabled = false;
  }
  if (ui.beltSpeed) {
    const beltEnabled = state.feedMode === 'conveyor' && !(busy && phase !== 'HOMING' && !isWaitingConveyor());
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
  const phase = cellPhase();
  if (isCycleBusy() && phase !== 'HOMING') {
    const resumeNote = state.autoLoop ? 'and continues Auto-Demo' : 'and idles the arms';
    requestConfirm({
      title: `Switch Door feed to ${next === 'conveyor' ? 'Conveyor' : 'Rack'}?`,
      detail: `A cycle is in phase ${phase}. Switching restarts the cell for ${next === 'conveyor' ? 'Conveyor' : 'Rack'} feed ${resumeNote}.`,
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
  for (const st of stations) {
    if (st.eoatDoorId != null && st.fittedSlot === null) {
      dropEoatDoorToPool(st);
    }
  }
  startAllStations(slot);
  const phase = cellPhase();
  if (isWaitingConveyor()) {
    announceAction(`Waiting for Bay ${slot} doors (R+L) at conveyor pick windows.`, { warn: true });
  } else if (state.linePhase) {
    announceAction(`Line feed for Bay ${slot}: ${phase.replaceAll('_', ' ').toLowerCase()}.`);
  } else {
    announceAction(`Dual-side Pick & Fit started for Bay ${slot}.`);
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

function dropEoatDoorToPool(st) {
  const eoat = doorById(st.eoatDoorId);
  if (eoat) {
    detachDoorMeshToWorld(eoat);
    releaseDoorToPool(eoat);
  }
  st.eoatDoorId = null;
  st.vacuumOn = false;
  st.clampClosed = false;
  if (state.feedMode === 'conveyor') {
    for (let lane = 0; lane < 2; lane++) {
      if (!doorById(st.beltDoorId[lane]) || doorById(st.beltDoorId[lane]).status !== 'belt') {
        spawnDoorOnConveyor(st, lane);
      }
    }
  }
}

function runHome() {
  const phase = cellPhase();
  if (phase === 'HOMING') {
    announceAction('Already homing.', { warn: true });
    return;
  }
  if (state.linePhase) {
    announceAction('Robots are already at home during BIW line transfer.', { warn: true });
    return;
  }
  if (isCarryingDoor()) {
    requestConfirm({
      title: 'Home while carrying doors?',
      detail: 'Vacuum would release mid-air and leave doors out of rack. Abort restores the cell cleanly instead.',
      confirmLabel: 'Home anyway',
      onConfirm: () => {
        state.autoLoop = false;
        ui.autoLoop.checked = false;
        for (const st of stations) {
          dropEoatDoorToPool(st);
          enterReturnHome(st);
          st.phase = 'HOMING';
          st.detail = `${st.shortLabel}: Returning robot arm to home posture.`;
        }
        announceAction('Homing after releasing carried doors.', { warn: true });
        syncControlInteractivity();
      },
    });
    return;
  }
  state.autoLoop = false;
  ui.autoLoop.checked = false;
  for (const st of stations) {
    st.vacuumOn = false;
    st.clampClosed = false;
    enterReturnHome(st);
    st.phase = 'HOMING';
    st.detail = `${st.shortLabel}: Returning robot arm to home posture.`;
  }
  announceAction('Homing both robot arms.');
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
  const phase = cellPhase();
  if (isCycleBusy() && phase !== 'HOMING') {
    requestConfirm({
      title: 'Restart pick-and-fit?',
      detail: `A cycle is already in phase ${phase}. Restarting abandons the current motion and starts Bay ${state.stockSlot} from pre-pick.`,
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
      ? 'Stops Auto-Demo, respawns doors upstream on both conveyors, and idles both arms. Completed-cycle count is kept.'
      : 'Stops Auto-Demo, returns doors to both stock racks, and idles both arms. Completed-cycle count is kept.',
    confirmLabel: 'Abort & restore',
    onConfirm: () => runAbortReset(state.feedMode === 'conveyor'
      ? 'Cycle aborted — doors respawned on both conveyors, robots idle.'
      : 'Cycle aborted — cell restored to stock / idle.'),
  });
});

ui.btnHome.addEventListener('click', () => {
  runHome();
});

ui.btnLatch.addEventListener('click', () => {
  if (!anyStationFitted()) {
    announceAction('Blocked: no fitted doors to latch yet. Run Pick & Fit to completion first.', { warn: true });
    return;
  }
  const phase = cellPhase();
  if (!(isIdleLike() || phase === 'HOMING')) {
    announceAction(`Blocked: latch waits until Done/Idle (now ${phase}).`, { warn: true });
    return;
  }
  state.autoLoop = false;
  ui.autoLoop.checked = false;
  state.unlatched = !state.unlatched;
  for (const st of stations) {
    if (st.fittedSlot !== null) st.latchEngaged = !state.unlatched;
  }
  const msg = state.unlatched
    ? 'R+L doors unlatched (swinging outward on A-pillar hinges).'
    : 'R+L doors latched shut.';
  for (const st of stations) st.detail = msg;
  announceAction(msg);
  syncControlInteractivity();
});

ui.btnReset.addEventListener('click', () => {
  const phase = cellPhase();
  if (isCycleBusy() || isCarryingDoor()) {
    requestConfirm({
      title: 'Reset during active work?',
      detail: state.feedMode === 'conveyor'
        ? `Phase is ${phase}. Reset respawns doors upstream on both conveyors and idles both arms.`
        : `Phase is ${phase}. Reset restores doors to both racks and idles both arms (same recovery as Abort).`,
      confirmLabel: 'Reset cell',
      onConfirm: () => runAbortReset(state.feedMode === 'conveyor'
        ? 'Cell reset — doors respawned on both conveyors, robots idle.'
        : 'Cell reset — doors returned to stock, robots idle.'),
    });
    return;
  }
  runAbortReset(state.feedMode === 'conveyor'
    ? 'Cell reset — doors respawned on both conveyors, robots idle.'
    : 'Cell reset — doors returned to stock, robots idle.');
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
  for (const st of stations) {
    if (st.phase === 'IDLE') st.activeSlot = state.stockSlot;
  }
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
  const st = primaryStation();
  const st1 = stations[1];
  const fk = forwardKinematics(st.q, st.side);
  const { Jp } = computeJacobian(st.q, st.side);
  const qd = st.q.map((v, i) => (v - st.qPrev[i]) / Math.max(dt, 1e-4));
  let vx = 0, vy = 0, vz = 0;
  for (let j = 0; j < 7; j++) {
    vx += Jp[0][j] * qd[j];
    vy += Jp[1][j] * qd[j];
    vz += Jp[2][j] * qd[j];
  }
  const tcpSpeed = Math.hypot(vx, vy, vz);
  const reach = Math.hypot(fk.pos.x - st.q[0], fk.pos.y - ROBOT_Y[st.side]);
  const reachPct = (100 * reach) / MAX_ARM_REACH_M;
  const sigmaMin = minSingularValue3x7(Jp);
  const payloadKg = (st.vacuumOn ? DOOR_MASS_KG : 0.0) + (st1.vacuumOn ? DOOR_MASS_KG : 0.0);

  const fzPayload = -(st.vacuumOn ? DOOR_MASS_KG : 0.0) * 9.81;
  let powerW = 0;
  for (let i = 0; i < 7; i++) {
    const fPayload = Jp[2][i] * fzPayload;
    const fSelf = i === 2 ? -24.0 * Math.sin(st.q[2]) : i === 3 ? -10.0 * Math.cos(st.q[2] + st.q[3]) : 0;
    const tau = fPayload + fSelf + (i === 0 ? 4.0 * qd[0] : 0.6 * qd[i]);
    powerW += Math.abs(tau * qd[i]);
    const qUnit = i === 0 ? 'm' : 'rad';
    const fUnit = i === 0 ? 'N' : 'Nm';
    jointRows[i][1].textContent = `${st.q[i] >= 0 ? '+' : ''}${st.q[i].toFixed(3)} ${qUnit}`;
    jointRows[i][2].textContent = `${tau >= 0 ? '+' : ''}${tau.toFixed(1)} ${fUnit}`;
  }

  const s = st.activeSlot;
  const carT = getCarTarget(0);
  const posErrMm = st.doorPos[s].distanceTo(carT) * 1000;
  const targetQuat = new THREE.Quaternion();
  const angErrDeg = THREE.MathUtils.radToDeg(st.doorQuat[s].angleTo(targetQuat));
  const doorHingePos = new THREE.Vector3(0.252, 0, 0.04).applyQuaternion(st.doorQuat[s]).add(st.doorPos[s]);
  const carHingePos = new THREE.Vector3(carT.x + 0.252, carT.y, carT.z + 0.04);
  const doorLatchPos = new THREE.Vector3(-0.250, 0, -0.03).applyQuaternion(st.doorQuat[s]).add(st.doorPos[s]);
  const carLatchPos = new THREE.Vector3(carT.x - 0.250, carT.y, carT.z - 0.03);
  const hingeGapMm = doorHingePos.distanceTo(carHingePos) * 1000;
  const latchGapMm = doorLatchPos.distanceTo(carLatchPos) * 1000;

  const phase = cellPhase();
  const idleLike = isIdleLike();
  const guide = PHASE_GUIDE[phase];
  if (idleLike) {
    ui.badge.textContent = 'READY';
    ui.badge.className = 'badge badge-idle';
  } else if (phase === 'HOMING') {
    ui.badge.textContent = 'HOMING';
    ui.badge.className = 'badge badge-busy';
  } else if (phase === 'WAIT_CONVEYOR') {
    ui.badge.textContent = 'WAIT BELT';
    ui.badge.className = 'badge badge-busy';
  } else if (phase === 'DEPART_CAR') {
    ui.badge.textContent = 'DEPART';
    ui.badge.className = 'badge badge-busy';
  } else if (phase === 'CLEAR_STATION') {
    ui.badge.textContent = 'CLEAR';
    ui.badge.className = 'badge badge-busy';
  } else if (phase === 'ARRIVE_BIW') {
    ui.badge.textContent = 'ARRIVE';
    ui.badge.className = 'badge badge-busy';
  } else {
    ui.badge.textContent = 'ACTIVE';
    ui.badge.className = 'badge badge-run';
  }
  ui.phaseName.textContent = guide
    ? `${phase} · R+L Door ${s}`
    : `PHASE: ${phase} (Door ${s})`;
  ui.phaseDetail.textContent = st.detail;
  ui.tGrip.textContent = `${st.vacuumOn || st1.vacuumOn ? 'ON' : 'OFF'} / ${st.clampClosed || st1.clampClosed ? 'CLOSED' : 'OPEN'}`;
  ui.tMounts.textContent = `${st.hingeEngaged && st1.hingeEngaged ? 'SEATED (R+L)' : (st.hingeEngaged || st1.hingeEngaged ? 'PARTIAL' : 'OPEN')} / ${!state.unlatched && anyStationFitted() ? 'LOCKED' : 'OPEN'}`;
  ui.tErr.textContent = `${posErrMm.toFixed(2)} mm / ${angErrDeg.toFixed(2)} deg`;
  ui.tGaps.textContent = `${hingeGapMm.toFixed(1)} mm / ${latchGapMm.toFixed(1)} mm`;
  ui.tCycle.textContent = `${st.cycleTime.toFixed(2)} s / ${state.completedCycles} done`;
  ui.tVerified.textContent = st.fitVerified && st1.fitVerified ? 'PASS (R+L <= 0.05 mm)' : 'PENDING';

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

function stepStation(st, dt) {
  st.qPrev = st.q.slice();
  if (st.phase !== 'IDLE' && st.phase !== 'DONE' && st.phase !== 'HOMING' && !state.linePhase) {
    st.cycleTime += dt;
  }

  if (state.linePhase) {
    return;
  }
  if (st.segTraj) {
    st.segElapsed += dt;
    const u = st.segElapsed / st.segDuration;
    st.q = sampleTrajectory(st.segTraj, u);
    if (u >= 1.0) {
      st.segTraj = null;
      if (st.phase === 'PRE_PICK') enterApproachPick(st);
      else if (st.phase === 'APPROACH_PICK') enterGrasp(st);
      else if (st.phase === 'LIFT_FROM_STOCK') enterRetractStock(st);
      else if (st.phase === 'RETRACT_FROM_STOCK') enterSwingToCar(st);
      else if (st.phase === 'SWING_TO_CAR') enterPreFitAlign(st);
      else if (st.phase === 'PRE_FIT_ALIGN') enterInsertDoor(st);
      else if (st.phase === 'INSERT_DOOR') enterSeatAndLatch(st);
      else if (st.phase === 'SEAT_AND_LATCH') {
        st.phase = 'SEAT_SETTLE';
        st.dwellTimer = 0.25 / state.speedScale;
      } else if (st.phase === 'RELEASE_AND_RETRACT') enterReturnHome(st);
      else if (st.phase === 'RETURN_HOME') {
        st.phase = 'VERIFY_SETTLED';
        st.detail = `${st.shortLabel}: Robot parked; verifying settled door fit accuracy...`;
        st.dwellTimer = 0.45;
      } else if (st.phase === 'HOMING') {
        st.phase = 'IDLE';
        st.detail = `${st.shortLabel}: Robot at home posture.`;
      }
    }
  } else if (st.phase === 'WAIT_CONVEYOR') {
    if (isDoorReady(st, st.activeSlot)) {
      if (st.waitHoldTimer > 0) {
        st.waitHoldTimer -= dt;
        const belt = doorById(st.beltDoorId[st.activeSlot]);
        st.detail = `WAIT — ${st.shortLabel} Bay ${st.activeSlot} door #${belt?.id ?? '?'} held at window (BIW-${String(state.biwSerial).padStart(2, '0')}).`;
      } else {
        enterPrePick(st);
      }
    }
  } else if (st.phase === 'GRASP') {
    if (!st.vacuumOn || st.eoatDoorId == null) {
      if (state.feedMode === 'conveyor') {
        st.phase = 'WAIT_CONVEYOR';
        st.detail = `${st.shortLabel}: Grasp missed — waiting for door at Bay ${st.activeSlot} window…`;
      } else {
        st.phase = 'IDLE';
        st.detail = `${st.shortLabel}: Grasp missed — ready for next command.`;
      }
      st.dwellTimer = 0;
      st.segTraj = null;
    } else {
      st.dwellTimer -= dt;
      if (st.dwellTimer <= 0) enterLift(st);
    }
  } else if (st.phase === 'SEAT_SETTLE') {
    st.dwellTimer -= dt;
    if (st.dwellTimer <= 0) enterReleaseAndRetract(st);
  } else if (st.phase === 'VERIFY_SETTLED') {
    st.dwellTimer -= dt;
    if (st.dwellTimer <= 0) {
      st.fitVerified = true;
      st.phase = 'DONE';
      st.detail = `${st.shortLabel}: Door #${st.fittedDoorId ?? st.activeSlot} fitted on BIW-${String(state.biwSerial).padStart(2, '0')}.`;
    }
  }
}

function tick(now) {
  requestAnimationFrame(tick);
  const dt = Math.min(0.05, (now - lastTime) / 1000);
  lastTime = now;

  if (state.linePhase) {
    for (const st of stations) st.qPrev = st.q.slice();
    updateCarAdvance(dt);
  } else {
    for (const st of stations) {
      stepStation(st, dt);
    }
    if (allStationsDone() && !state.biwDoneCounted) {
      state.biwDoneCounted = true;
      state.completedCycles += 1;
      state.dwellTimer = 2.2;
      setStationSignal('green');
      const msg = `GREEN SIGNAL — Both R+L doors fitted on BIW-${String(state.biwSerial).padStart(2, '0')}; next BIW cleared to advance.`;
      for (const st of stations) st.detail = msg;
    } else if (state.autoLoop && allStationsDone()) {
      state.dwellTimer -= dt;
      if (state.dwellTimer <= 0) {
        beginCarAdvance(state.stockSlot);
      }
    } else if (state.autoLoop && stations.every((st) => st.phase === 'IDLE')) {
      state.dwellTimer -= dt;
      if (state.dwellTimer <= 0) {
        startAllStations(state.stockSlot);
      }
    }
  }

  for (const st of stations) {
    const targetClamp = st.clampClosed ? 1.0 : 0.0;
    st.clampNorm += (targetClamp - st.clampNorm) * 0.22;
    st.hw.clampTop.position.z = 0.068 - 0.026 * st.clampNorm;
    st.hw.clampBot.position.z = -0.068 + 0.026 * st.clampNorm;
    st.hw.vacLed.visible = st.vacuumOn;
    applyJoints(st.hw, st.q);
  }

  updateAllConveyors(dt);
  updateCarConveyor(dt);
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
