/**
 * @file train.test.ts
 * @brief Train model structure and posing, the nose against the POV frustum (R-NDC), and
 *        disposal of the group.
 */
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { povPose } from '../src/camera/pov';
import { resizeCamera } from '../src/camera/fov';
import { toThree } from '../src/scene/coords';
import { disposeObject } from '../src/scene/dispose';
import { PALETTE } from '../src/scene/palette';
import { buildTrain, poseTrain } from '../src/scene/train';
import type { CarPose } from '../src/sim/snapshot';

const HEARTLINE = 1.1;
const CAR_SPACING = 2.8;

/** A level straight track along +x: car i's heartline point is i * 2.8 m behind the lead car. */
function straightCars(count: number): CarPose[] {
  return Array.from({ length: count }, (_, i) => ({
    pos: [-CAR_SPACING * i, 0, 3 + HEARTLINE],
    tangent: [1, 0, 0],
    up: [0, 0, 1],
  }));
}

describe('buildTrain', () => {
  it('names the cars car-0 .. car-(n-1)', () => {
    const train = buildTrain(6);
    for (let i = 0; i < 6; i++) {
      expect(train.getObjectByName(`car-${i}`)).toBeDefined();
    }
    expect(train.getObjectByName('car-6')).toBeUndefined();
    expect(train.children).toHaveLength(6);
  });

  it('gives only the lead car a nose', () => {
    const train = buildTrain(3);
    expect(train.getObjectByName('car-0')?.getObjectByName('nose')).toBeDefined();
    expect(train.getObjectByName('car-1')?.getObjectByName('nose')).toBeUndefined();
    expect(train.getObjectByName('car-2')?.getObjectByName('nose')).toBeUndefined();
  });

  it('puts two rows of two seats in every car', () => {
    const train = buildTrain(2);
    for (const car of train.children) {
      const seats = car.children.filter((c) => c.name.startsWith('seat'));
      expect(seats).toHaveLength(4);
    }
  });

  it('paints the nose with the palette: blue wedge, red and yellow accent', () => {
    const nose = buildTrain(1).getObjectByName('nose');
    expect(nose).toBeInstanceOf(THREE.Mesh);
    const colourOf = (object: THREE.Object3D | undefined): number => {
      const mesh = object as THREE.Mesh;
      return (mesh.material as THREE.MeshStandardMaterial).color.getHex(THREE.SRGBColorSpace);
    };
    expect(colourOf(nose)).toBe(PALETTE.car);
    expect(colourOf(nose?.getObjectByName('nose-accent-red'))).toBe(PALETTE.noseRed);
    expect(colourOf(nose?.getObjectByName('nose-accent-yellow'))).toBe(PALETTE.noseYellow);
  });

  it('disposes cleanly', () => {
    expect(() => disposeObject(buildTrain(2))).not.toThrow();
  });
});

describe('poseTrain', () => {
  it('puts car-3 at pos - 1.1 * up, converted', () => {
    const train = buildTrain(6);
    const cars = straightCars(6);
    poseTrain(train, cars, HEARTLINE);
    const car = train.getObjectByName('car-3');
    const pose = cars[3] as CarPose;
    const expected = toThree(
      pose.pos[0] - HEARTLINE * pose.up[0],
      pose.pos[1] - HEARTLINE * pose.up[1],
      pose.pos[2] - HEARTLINE * pose.up[2],
    );
    expect(car?.position.distanceTo(expected)).toBeLessThan(1e-12);
  });

  it('orients the car with +z forward, +y up and +x to the rider left', () => {
    const train = buildTrain(1);
    // Tangent +y (north), up +z: left = up x tangent = -x (west).
    poseTrain(train, [{ pos: [5, 6, 7], tangent: [0, 1, 0], up: [0, 0, 1] }], HEARTLINE);
    const q = (train.getObjectByName('car-0') as THREE.Object3D).quaternion;
    const near = (a: THREE.Vector3, b: THREE.Vector3): void => {
      expect(a.distanceTo(b)).toBeLessThan(1e-12);
    };
    near(new THREE.Vector3(0, 0, 1).applyQuaternion(q), toThree(0, 1, 0));
    near(new THREE.Vector3(0, 1, 0).applyQuaternion(q), toThree(0, 0, 1));
    near(new THREE.Vector3(1, 0, 0).applyQuaternion(q), toThree(-1, 0, 0));
  });

  it('throws when the pose count does not match the car count', () => {
    expect(() => poseTrain(buildTrain(3), straightCars(2), HEARTLINE)).toThrow();
  });
});

describe('nose in the POV frustum (R-NDC)', () => {
  it('projects the highest front vertex into NDC y in [-0.6, -0.4] at 16:9', () => {
    const train = buildTrain(6);
    const cars = straightCars(6);
    poseTrain(train, cars, HEARTLINE);
    train.updateMatrixWorld(true);

    const camera = new THREE.PerspectiveCamera();
    resizeCamera(camera, 1280, 720, 110);
    const pose = povPose(cars[0] as CarPose);
    camera.position.copy(pose.position);
    camera.quaternion.copy(pose.quaternion);
    camera.updateMatrixWorld(true);

    const nose = train.getObjectByName('nose') as THREE.Mesh;
    const positions = nose.geometry.getAttribute('position');
    const world: THREE.Vector3[] = [];
    for (let i = 0; i < positions.count; i++) {
      world.push(
        new THREE.Vector3().fromBufferAttribute(positions, i).applyMatrix4(nose.matrixWorld),
      );
    }
    // Forward is +x in Three axes for this track. Front = the largest x, then the highest.
    const frontX = Math.max(...world.map((v) => v.x));
    const front = world.filter((v) => v.x > frontX - 1e-9);
    const top = front.reduce((a, b) => (b.y > a.y ? b : a));
    const ndc = top.clone().project(camera);
    expect(ndc.y).toBeGreaterThanOrEqual(-0.6);
    expect(ndc.y).toBeLessThanOrEqual(-0.4);
    // The nose is ahead of the camera and inside the horizontal frustum.
    expect(Math.abs(ndc.x)).toBeLessThan(1);
    expect(ndc.z).toBeLessThan(1);
  });

  it('keeps every nose vertex below the horizon of the rider', () => {
    const train = buildTrain(1);
    const cars = straightCars(1);
    poseTrain(train, cars, HEARTLINE);
    train.updateMatrixWorld(true);
    const nose = train.getObjectByName('nose') as THREE.Mesh;
    const eyeY = 3 + HEARTLINE;
    const positions = nose.geometry.getAttribute('position');
    for (let i = 0; i < positions.count; i++) {
      const v = new THREE.Vector3()
        .fromBufferAttribute(positions, i)
        .applyMatrix4(nose.matrixWorld);
      expect(v.y).toBeLessThan(eyeY);
    }
  });
});
