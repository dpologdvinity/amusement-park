/**
 * @file app.ts
 * @brief `App`: wires the WASM simulator, the fixed-step loop, the scene, the train, the two
 *        cameras, the fisheye composer, the HUD and the controls into one render loop.
 *
 * Each animation frame: `loop.advance(dt)` runs the physics steps that wall time covers, the view
 * (interpolated between the last two snapshots) poses the train and the active camera, the HUD
 * reads the same view, and the composer renders (scene -> optional fisheye -> sRGB output).
 * Physics stays in C++; this file only forwards time and commands to it.
 */
import * as THREE from 'three';
import { EffectComposer } from 'three/examples/jsm/postprocessing/EffectComposer.js';
import { OutputPass } from 'three/examples/jsm/postprocessing/OutputPass.js';
import { RenderPass } from 'three/examples/jsm/postprocessing/RenderPass.js';
import type { ShaderPass } from 'three/examples/jsm/postprocessing/ShaderPass.js';
import { HORIZONTAL_FOV_DEG, resizeCamera } from './camera/fov';
import { createFisheyePass, FISHEYE_K } from './camera/fisheye';
import { OrbitFollow } from './camera/orbit';
import { povPose } from './camera/pov';
import { toThree } from './scene/coords';
import { disposeObject } from './scene/dispose';
import { buildEnvironment, GROUND_Z } from './scene/environment';
import { buildSupportGroup, planSupports } from './scene/supports';
import { buildTrackGroup, styleRanges } from './scene/trackMesh';
import { buildTrain, poseTrain } from './scene/train';
import { CoasterSim, fetchTrack } from './sim/api';
import { FixedStepLoop } from './sim/loop';
import { keyToCommand, RideController, type Command } from './ui/controller';
import { Hud } from './ui/hud';

/** Where the baked track is served from (`npm run build:track` writes it to `public/`). */
const TRACK_URL = 'ride-of-steel.trk';

/** Camera clipping planes (m); far stays beyond the 4 km sky dome. */
const NEAR = 0.1;
const FAR = 5000;
/** Vertical FOV of the outside camera (degrees). */
const ORBIT_FOV_DEG = 60;
/** MSAA samples of the composer's render target (the composer bypasses the canvas antialiasing). */
const MSAA_SAMPLES = 4;

/**
 * Probe for WebGL on a throw-away canvas (a context created on the ride canvas would fix its
 * attributes before the renderer can ask for its own).
 * @throws Error("WebGL is not available in this browser")
 */
function assertWebGl(): void {
  const probe = document.createElement('canvas');
  const gl = probe.getContext('webgl2') ?? probe.getContext('webgl');
  if (gl === null) {
    throw new Error('WebGL is not available in this browser');
  }
  gl.getExtension('WEBGL_lose_context')?.loseContext(); // free the probe's GPU context
}

export class App {
  private readonly canvas: HTMLCanvasElement;
  private readonly renderer: THREE.WebGLRenderer;
  private readonly composer: EffectComposer;
  private readonly renderPass: RenderPass;
  private readonly fisheyePass: ShaderPass;
  private readonly scene = new THREE.Scene();
  private readonly povCamera = new THREE.PerspectiveCamera(HORIZONTAL_FOV_DEG, 1, NEAR, FAR);
  private readonly orbitCamera = new THREE.PerspectiveCamera(ORBIT_FOV_DEG, 1, NEAR, FAR);
  private readonly orbit: OrbitFollow;
  private readonly train: THREE.Group;
  private readonly loop: FixedStepLoop;
  private readonly controller: RideController;
  private readonly hud: Hud;
  private readonly onKeyDown: (event: KeyboardEvent) => void;
  private readonly onResize: () => void;
  private rafId = 0;
  private lastFrameMs: number | null = null;
  private disposed = false;

  /**
   * Check for WebGL, download and load the track, and start the ride loop.
   * @param root element that receives the canvas and the HUD
   * @throws Error naming the cause (no WebGL, track download or load failure)
   */
  static async start(root: HTMLElement): Promise<App> {
    assertWebGl();
    const sim = await CoasterSim.load(await fetchTrack(TRACK_URL));
    sim.reset();
    return new App(root, sim);
  }

  private constructor(
    root: HTMLElement,
    private readonly sim: CoasterSim,
  ) {
    this.canvas = document.createElement('canvas');
    this.canvas.id = 'ride-canvas';
    root.append(this.canvas);
    this.renderer = new THREE.WebGLRenderer({ canvas: this.canvas, antialias: true });

    // Scene: environment, track, supports, train.
    const { trackSamples: samples, zones, trackLength, heartlineHeight } = sim;
    const styles = styleRanges(zones, trackLength);
    this.scene.add(
      buildEnvironment(),
      buildTrackGroup(samples, zones, heartlineHeight, trackLength),
      buildSupportGroup(planSupports(samples, heartlineHeight, GROUND_Z, trackLength, styles)),
    );
    this.train = buildTrain(sim.snapshot().cars.length);
    this.scene.add(this.train);

    this.loop = new FixedStepLoop(sim, trackLength);
    this.controller = new RideController(sim, this.loop);
    this.orbit = new OrbitFollow(this.orbitCamera, this.canvas);

    // Composer: scene -> fisheye (off by default) -> sRGB output.
    const target = new THREE.WebGLRenderTarget(1, 1, {
      type: THREE.HalfFloatType,
      samples: MSAA_SAMPLES,
    });
    this.composer = new EffectComposer(this.renderer, target);
    this.renderPass = new RenderPass(this.scene, this.povCamera);
    this.fisheyePass = createFisheyePass(FISHEYE_K);
    this.fisheyePass.enabled = false;
    this.composer.addPass(this.renderPass);
    this.composer.addPass(this.fisheyePass);
    this.composer.addPass(new OutputPass());

    this.hud = new Hud(root, (cmd) => {
      this.apply(cmd);
    });
    this.hud.setTrack(samples);
    this.syncToggles();

    this.onResize = (): void => {
      this.resize();
    };
    this.onKeyDown = (event: KeyboardEvent): void => {
      if (event.ctrlKey || event.metaKey || event.altKey) return;
      const cmd = keyToCommand(event.key);
      if (cmd === null) return;
      event.preventDefault(); // Space must not scroll or press a focused button
      if (!event.repeat) this.apply(cmd);
    };
    window.addEventListener('resize', this.onResize);
    window.addEventListener('keydown', this.onKeyDown);
    this.resize();
    this.rafId = requestAnimationFrame(this.frame);
  }

  /** Run a command and bring the camera, composer and HUD in line with the new state. */
  private apply(cmd: Command): void {
    this.controller.run(cmd);
    if (cmd === 'camera' && this.controller.cameraMode === 'orbit') {
      this.orbit.reset(); // a stale target must not make the outside view jump
    }
    this.syncToggles();
  }

  private syncToggles(): void {
    const orbit = this.controller.cameraMode === 'orbit';
    this.renderPass.camera = orbit ? this.orbitCamera : this.povCamera;
    this.fisheyePass.enabled = this.controller.fisheye;
    this.hud.setVisible(this.controller.hudVisible);
    this.hud.setToggles({
      orbit,
      fisheye: this.controller.fisheye,
      hud: this.controller.hudVisible,
    });
  }

  /** Fit the renderer, composer, cameras and fisheye aspect to the window and its pixel ratio. */
  private resize(): void {
    const width = window.innerWidth;
    const height = window.innerHeight;
    if (!(width > 0) || !(height > 0)) return; // minimised: keep the last good size
    const ratio = window.devicePixelRatio;
    this.renderer.setPixelRatio(ratio);
    this.renderer.setSize(width, height, false); // CSS (hud.css) sizes the element
    this.composer.setPixelRatio(ratio);
    this.composer.setSize(width, height);
    resizeCamera(this.povCamera, width, height, HORIZONTAL_FOV_DEG);
    this.orbitCamera.aspect = width / height;
    this.orbitCamera.updateProjectionMatrix();
    const aspect = this.fisheyePass.uniforms['aspect'];
    if (aspect !== undefined) aspect.value = width / height;
  }

  /** One animation frame. Long gaps (hidden tab) are absorbed by the loop's per-frame step cap. */
  private readonly frame = (nowMs: number): void => {
    this.rafId = requestAnimationFrame(this.frame);
    const elapsed = this.lastFrameMs === null ? 0 : (nowMs - this.lastFrameMs) / 1000;
    this.lastFrameMs = nowMs;
    this.loop.advance(elapsed);

    const view = this.loop.view();
    poseTrain(this.train, view.cars, this.sim.heartlineHeight);
    const lead = view.cars[0];
    if (lead !== undefined) {
      if (this.controller.cameraMode === 'pov') {
        const pose = povPose(lead);
        this.povCamera.position.copy(pose.position);
        this.povCamera.quaternion.copy(pose.quaternion);
      } else {
        this.orbit.update(toThree(...lead.pos));
      }
    }
    this.hud.update(
      view,
      { paused: this.loop.paused },
      lead === undefined ? undefined : [lead.pos[0], lead.pos[1]],
    );
    this.composer.render();
  };

  /** Stop the loop, remove listeners and the DOM, and release GPU resources. */
  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    cancelAnimationFrame(this.rafId);
    window.removeEventListener('resize', this.onResize);
    window.removeEventListener('keydown', this.onKeyDown);
    this.orbit.dispose();
    this.hud.dispose();
    disposeObject(this.scene);
    this.fisheyePass.dispose();
    this.composer.dispose();
    this.renderer.dispose();
    this.canvas.remove();
  }
}
