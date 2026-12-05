/**
 * @file train.ts
 * @brief The train model and its posing from the simulator's car poses.
 *
 * Car-local frame (what `poseTrain` aligns to the track): origin on the rail-plane centre
 * (heartline minus the heartline height along `up`), +x to the rider's left, +y up, +z forward
 * along the tangent. The front row of seats sits at z = 0, so the lead car's POV camera
 * (heartline + 0.40 m left) is directly above its front-left seat.
 *
 * Geometry (spec 6.4, my call): a 2.3 m x 1.6 m x 0.9 m open tub starting 0.2 m above the rail
 * plane, two rows of two black seats, and on car 0 only a blue nose wedge 1.2 m long with an
 * abstract red and yellow diamond (deliberately not the Superman shield).
 */
import * as THREE from 'three';
import { carQuaternion, toThree } from './coords';
import { PALETTE } from './palette';
import type { CarPose } from '../sim/snapshot';

/** Body envelope (m). */
const BODY_LENGTH = 2.3;
const BODY_WIDTH = 1.6;
const BODY_HEIGHT = 0.9;
const BODY_CLEARANCE = 0.2; // above the rail plane
const WALL = 0.08;
const FLOOR = 0.1;
/** Body spans z in [-(BODY_LENGTH - BODY_FRONT), BODY_FRONT]; the front row sits at z = 0. */
const BODY_FRONT = 0.3;
/**
 * The side walls end at the front row (z = 0), level with the rider's eyes, so they never fill
 * the POV frame's lower-left corner (they would sit exactly on the eye-level plane).
 */
const SIDE_LENGTH = BODY_LENGTH - BODY_FRONT;
const ROW_SPACING = 1.1;
const SEAT_X = 0.35;

/**
 * Nose wedge: starts at the body front and is 1.2 m long. The top slopes from NOSE_BACK_TOP at
 * the body down to NOSE_TIP_TOP at the tip. NOSE_TIP_TOP is tuned so that, from the POV camera
 * (1.1 m above the rail plane, 110 degree horizontal FOV, 16:9) the tip's top edge projects to
 * NDC y about -0.5: the nose fills the bottom quarter of the frame (spec 6.4, R-NDC).
 */
const NOSE_LENGTH = 1.2;
const NOSE_BACK_TOP = 0.9;
const NOSE_TIP_TOP = 0.5;
const NOSE_TIP_HALF_WIDTH = 0.25;

type V3 = readonly [number, number, number];

/** Append a quad (a, b, c, d) as two triangles wound so the face points away from `inside`. */
function pushQuad(out: number[], a: V3, b: V3, c: V3, d: V3, inside: V3): void {
  const ab = new THREE.Vector3(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
  const ac = new THREE.Vector3(c[0] - a[0], c[1] - a[1], c[2] - a[2]);
  const normal = ab.cross(ac);
  const toFace = new THREE.Vector3(a[0] - inside[0], a[1] - inside[1], a[2] - inside[2]);
  const order = normal.dot(toFace) >= 0 ? [a, b, c, a, c, d] : [a, c, b, a, d, c];
  for (const v of order) {
    out.push(v[0], v[1], v[2]);
  }
}

/** A flat-shaded convex hexahedron from 4 back and 4 front corners (each ordered around). */
function hexahedron(back: [V3, V3, V3, V3], front: [V3, V3, V3, V3]): THREE.BufferGeometry {
  const all = [...back, ...front];
  const inside: V3 = [
    all.reduce((s, v) => s + v[0], 0) / 8,
    all.reduce((s, v) => s + v[1], 0) / 8,
    all.reduce((s, v) => s + v[2], 0) / 8,
  ];
  const positions: number[] = [];
  pushQuad(positions, back[0], back[1], back[2], back[3], inside);
  pushQuad(positions, front[0], front[1], front[2], front[3], inside);
  for (let i = 0; i < 4; i++) {
    const j = (i + 1) % 4;
    pushQuad(positions, back[i] as V3, back[j] as V3, front[j] as V3, front[i] as V3, inside);
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geometry.computeVertexNormals();
  return geometry;
}

/** The blue nose wedge (a Mesh named `nose`) with its diamond accent as children. */
function buildNose(body: THREE.Material): THREE.Mesh {
  const z0 = BODY_FRONT;
  const z1 = BODY_FRONT + NOSE_LENGTH;
  const w = BODY_WIDTH / 2;
  const t = NOSE_TIP_HALF_WIDTH;
  const bottom = BODY_CLEARANCE;
  const geometry = hexahedron(
    [
      [-w, bottom, z0],
      [w, bottom, z0],
      [w, NOSE_BACK_TOP, z0],
      [-w, NOSE_BACK_TOP, z0],
    ],
    [
      [-t, bottom, z1],
      [t, bottom, z1],
      [t, NOSE_TIP_TOP, z1],
      [-t, NOSE_TIP_TOP, z1],
    ],
  );
  const nose = new THREE.Mesh(geometry, body);
  nose.name = 'nose';

  // The diamond lies on the sloping top face, centred 0.6 m along the nose.
  const slope = Math.atan2(NOSE_BACK_TOP - NOSE_TIP_TOP, NOSE_LENGTH);
  const zc = z0 + NOSE_LENGTH / 2;
  const yc = (NOSE_BACK_TOP + NOSE_TIP_TOP) / 2;
  const diamond = (
    name: string,
    hex: number,
    halfLength: number,
    halfWidth: number,
    layer: number,
  ): THREE.Mesh => {
    const shape = new THREE.Shape();
    shape.moveTo(0, halfLength);
    shape.lineTo(halfWidth, 0);
    shape.lineTo(0, -halfLength);
    shape.lineTo(-halfWidth, 0);
    shape.closePath();
    const material = new THREE.MeshStandardMaterial({
      color: new THREE.Color().setHex(hex),
      roughness: 0.5,
      metalness: 0.05,
      polygonOffset: true,
      polygonOffsetFactor: -layer,
      polygonOffsetUnits: -layer,
    });
    const mesh = new THREE.Mesh(new THREE.ShapeGeometry(shape), material);
    mesh.name = name;
    // Plane normal +z -> surface normal (0, cos, sin) of the top face. A 4 mm lift per layer
    // plus polygon offset avoids z-fighting.
    mesh.rotation.x = -Math.PI / 2 + slope;
    mesh.position.set(
      0,
      yc + Math.cos(slope) * 0.004 * layer,
      zc + Math.sin(slope) * 0.004 * layer,
    );
    return mesh;
  };
  nose.add(
    diamond('nose-accent-red', PALETTE.noseRed, 0.45, 0.3, 1),
    diamond('nose-accent-yellow', PALETTE.noseYellow, 0.22, 0.14, 2),
  );
  return nose;
}

/** Shared materials and geometries for every car of one train. */
interface CarParts {
  body: THREE.MeshStandardMaterial;
  seat: THREE.MeshStandardMaterial;
  floor: THREE.BoxGeometry;
  side: THREE.BoxGeometry;
  end: THREE.BoxGeometry;
  seatBase: THREE.BoxGeometry;
  seatBack: THREE.BoxGeometry;
}

function buildParts(): CarParts {
  const material = (hex: number): THREE.MeshStandardMaterial =>
    new THREE.MeshStandardMaterial({
      color: new THREE.Color().setHex(hex),
      roughness: 0.55,
      metalness: 0.05,
    });
  return {
    body: material(PALETTE.car),
    seat: material(PALETTE.seat),
    floor: new THREE.BoxGeometry(BODY_WIDTH, FLOOR, BODY_LENGTH),
    side: new THREE.BoxGeometry(WALL, BODY_HEIGHT, SIDE_LENGTH),
    end: new THREE.BoxGeometry(BODY_WIDTH - 2 * WALL, BODY_HEIGHT, WALL),
    seatBase: new THREE.BoxGeometry(0.5, 0.15, 0.5),
    seatBack: new THREE.BoxGeometry(0.5, 0.55, 0.1),
  };
}

/** One car: tub body plus two rows of two seats; `lead` adds the nose. */
function buildCar(index: number, parts: CarParts, lead: boolean): THREE.Group {
  const car = new THREE.Group();
  car.name = `car-${index}`;
  const zMid = BODY_FRONT - BODY_LENGTH / 2;
  const top = BODY_CLEARANCE + BODY_HEIGHT;
  const add = (mesh: THREE.Mesh, name: string, x: number, y: number, z: number): void => {
    mesh.name = name;
    mesh.position.set(x, y, z);
    car.add(mesh);
  };
  add(new THREE.Mesh(parts.floor, parts.body), 'floor', 0, BODY_CLEARANCE + FLOOR / 2, zMid);
  const sideY = top - BODY_HEIGHT / 2;
  const sideX = (BODY_WIDTH - WALL) / 2;
  const sideZ = -SIDE_LENGTH / 2;
  add(new THREE.Mesh(parts.side, parts.body), 'wall-left', sideX, sideY, sideZ);
  add(new THREE.Mesh(parts.side, parts.body), 'wall-right', -sideX, sideY, sideZ);
  add(
    new THREE.Mesh(parts.end, parts.body),
    'wall-rear',
    0,
    sideY,
    BODY_FRONT - BODY_LENGTH + WALL / 2,
  );
  for (const [row, z] of [
    ['front', 0],
    ['rear', -ROW_SPACING],
  ] as const) {
    for (const [side, x] of [
      ['left', SEAT_X],
      ['right', -SEAT_X],
    ] as const) {
      const seat = new THREE.Group();
      seat.name = `seat-${row}-${side}`;
      const base = new THREE.Mesh(parts.seatBase, parts.seat);
      base.position.set(0, 0.3 + 0.075, 0);
      const back = new THREE.Mesh(parts.seatBack, parts.seat);
      back.position.set(0, 0.3 + 0.15 + 0.275, -0.3);
      seat.add(base, back);
      seat.position.set(x, 0, z);
      car.add(seat);
    }
  }
  if (lead) {
    car.add(buildNose(parts.body));
  }
  return car;
}

/**
 * Build a train of `carCount` cars. Car i is the child named `car-${i}`; car 0 is the lead car and
 * owns the object named `nose`. Dispose with `disposeObject` when done.
 */
export function buildTrain(carCount: number): THREE.Group {
  if (!Number.isInteger(carCount) || carCount < 1) {
    throw new Error(`carCount must be a positive integer, got ${carCount}`);
  }
  const parts = buildParts();
  const train = new THREE.Group();
  train.name = 'train';
  for (let i = 0; i < carCount; i++) {
    train.add(buildCar(i, parts, i === 0));
  }
  return train;
}

/**
 * Place every car at its pose. A car's origin is its rail-plane centre, `pos - heartline * up`,
 * and its axes come from the tangent and up (see the file header).
 * @param heartline Rider heartline height above the rail plane (`sim.heartlineHeight`).
 * @throws Error if `cars.length` differs from the number of cars in `train`.
 */
export function poseTrain(train: THREE.Group, cars: readonly CarPose[], heartline: number): void {
  if (cars.length !== train.children.length) {
    throw new Error(`train has ${train.children.length} cars but ${cars.length} poses were given`);
  }
  cars.forEach((pose, i) => {
    const car = train.getObjectByName(`car-${i}`);
    if (car === undefined) {
      throw new Error(`train has no car-${i}`);
    }
    car.position.copy(
      toThree(
        pose.pos[0] - heartline * pose.up[0],
        pose.pos[1] - heartline * pose.up[1],
        pose.pos[2] - heartline * pose.up[2],
      ),
    );
    car.quaternion.copy(carQuaternion(pose.tangent, pose.up));
    car.updateMatrix();
  });
}
