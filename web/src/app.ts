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
import { FrameLoop } from './frameLoop';
import { Teardown } from './teardown';
import { CoasterSim, fetchTrack } from './sim/api';
import { FixedStepLoop } from './sim/loop';
import { keyToCommand, RideController, type Command } from './ui/controller';
import { Hud } from './ui/hud';
import { cappedPixelRatio, ViewportWatch } from './viewport';
import { warpSim } from './warp';

/** Where the baked track is served from (`npm run build:track` writes it to `public/`). */
const TRACK_URL = 'ride-of-steel.trk';

/** Camera clipping planes (m); far stays beyond the 4 km sky dome. */
const NEAR = 0.1;
const FAR = 5000;
/** Vertical FOV of the outside camera (degrees). */
const ORBIT_FOV_DEG = 60;
/** MSAA samples of the composer's render target (the composer bypasses the canvas antialiasing). */
const MSAA_SAMPLES = 4;
/** How long a lost WebGL context may take to come back before the ride gives up (ms). */
const CONTEXT_RESTORE_MS = 2000;

/**
 * Probe for WebGL 2 (Three.js r163+ no longer supports WebGL 1) on a throw-away canvas; a context
 * created on the ride canvas would fix its attributes before the renderer can ask for its own.
 * @throws Error("WebGL is not available in this browser (WebGL 2 is required)")
 */
function assertWebGl2(): void {
  const probe = document.createElement('canvas');
  const gl = probe.getContext('webgl2');
  if (gl === null) {
    throw new Error('WebGL is not available in this browser (WebGL 2 is required)');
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
  private readonly frames: FrameLoop;
  private readonly viewport = new ViewportWatch();
  /** Undo actions, in creation order; `teardown` runs them in reverse (also on a failed build). */
  private readonly cleanups = new Teardown();
  private lastFrameMs: number | null = null;

  /**
   * Check for WebGL, download and load the track, and start the ride loop.
   * @param root    element that receives the canvas and the HUD
   * @param onError called if a later frame throws; the app has already stopped and removed itself
   * @param warpSeconds if set, dispatch and fast-forward the sim this long before the first frame
   *                    (screenshots only; see warp.ts)
   * @throws Error naming the cause (no WebGL 2, track download or load failure)
   */
  static async start(
    root: HTMLElement,
    onError: (err: unknown) => void,
    warpSeconds: number | null = null,
  ): Promise<App> {
    assertWebGl2();
    const sim = await CoasterSim.load(await fetchTrack(TRACK_URL));
    if (warpSeconds === null) sim.reset();
    else await warpSim(sim, warpSeconds);
    return new App(root, sim, onError);
  }

  /** Build everything; if that throws, undo what was already built and rethrow. */
  private constructor(
    root: HTMLElement,
    private readonly sim: CoasterSim,
    onError: (err: unknown) => void,
  ) {
    // Every fatal error (a frame that threw, a context that never came back) ends here.
    const fail = (err: unknown): void => {
      try {
        this.dispose(); // never throws (Teardown isolates each cleanup), but be sure of the next line
      } finally {
        onError(err); // the user must always see the original error
      }
    };
    this.frames = new FrameLoop(this.frame, fail);
    this.canvas = document.createElement('canvas');
    this.canvas.id = 'ride-canvas';
    root.append(this.canvas);
    this.cleanups.add(() => {
      this.canvas.remove();
    });
    try {
      // Renderer, scene, cameras, composer, HUD and listeners; then start the loop.
      this.renderer = new THREE.WebGLRenderer({ canvas: this.canvas, antialias: true });
      this.cleanups.add(() => {
        this.renderer.forceContextLoss();
        this.renderer.dispose();
      });

      this.watchContextLoss(fail);

      // Scene: environment, track, supports, train.
      const { trackSamples: samples, zones, trackLength, heartlineHeight } = sim;
      const styles = styleRanges(zones, trackLength);
      this.addToScene(buildEnvironment());
      this.addToScene(buildTrackGroup(samples, zones, heartlineHeight, trackLength));
      this.addToScene(
        buildSupportGroup(
          planSupports(samples, heartlineHeight, GROUND_Z, trackLength, styles, zones),
        ),
      );
      this.train = buildTrain(sim.snapshot().cars.length);
      this.addToScene(this.train);

      this.loop = new FixedStepLoop(sim, trackLength);
      this.controller = new RideController(sim, this.loop);
      this.orbit = new OrbitFollow(this.orbitCamera, this.canvas);
      this.cleanups.add(() => {
        this.orbit.dispose();
      });

      // Composer: scene -> fisheye (off by default) -> sRGB output.
      const target = new THREE.WebGLRenderTarget(1, 1, {
        type: THREE.HalfFloatType,
        samples: MSAA_SAMPLES,
      });
      this.cleanups.add(() => {
        target.dispose();
      });
      this.composer = new EffectComposer(this.renderer, target);
      this.cleanups.add(() => {
        this.composer.dispose();
      });
      this.renderPass = new RenderPass(this.scene, this.povCamera);
      this.fisheyePass = createFisheyePass(FISHEYE_K);
      this.cleanups.add(() => {
        this.fisheyePass.dispose();
      });
      this.fisheyePass.enabled = false;
      this.composer.addPass(this.renderPass);
      this.composer.addPass(this.fisheyePass);
      this.composer.addPass(new OutputPass());

      this.hud = new Hud(root, (cmd) => {
        this.apply(cmd);
      });
      this.cleanups.add(() => {
        this.hud.dispose();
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
      this.cleanups.add(() => {
        window.removeEventListener('resize', this.onResize);
        window.removeEventListener('keydown', this.onKeyDown);
      });
      this.resize();
      this.cleanups.add(() => {
        this.frames.stop();
      });
      this.frames.start();
    } catch (err) {
      this.teardown();
      throw err;
    }
  }

  /**
   * Treat a lost WebGL context as fatal unless the browser restores it within
   * `CONTEXT_RESTORE_MS`. `preventDefault` on the loss event is what allows a restore at all.
   */
  private watchContextLoss(fail: (err: unknown) => void): void {
    let timer: ReturnType<typeof setTimeout> | null = null;
    const clear = (): void => {
      if (timer !== null) clearTimeout(timer);
      timer = null;
    };
    const onLost = (event: Event): void => {
      event.preventDefault();
      clear();
      timer = setTimeout(() => {
        timer = null;
        fail(new Error('The graphics context was lost'));
      }, CONTEXT_RESTORE_MS);
    };
    this.canvas.addEventListener('webglcontextlost', onLost);
    this.canvas.addEventListener('webglcontextrestored', clear);
    this.cleanups.add(() => {
      clear();
      this.canvas.removeEventListener('webglcontextlost', onLost);
      this.canvas.removeEventListener('webglcontextrestored', clear);
    });
  }

  /** Add a group to the scene and register its disposal the moment it exists. */
  private addToScene(group: THREE.Group): void {
    this.scene.add(group);
    this.cleanups.add(() => {
      disposeObject(group);
    });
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
    const ratio = cappedPixelRatio(window.devicePixelRatio);
    this.viewport.update(width, height, ratio);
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
    // Re-check every frame: a devicePixelRatio change (moving to another monitor) fires no resize.
    if (this.viewport.update(window.innerWidth, window.innerHeight, window.devicePixelRatio)) {
      this.resize();
    }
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
    this.teardown();
  }

  /** Run every cleanup once, newest first. Safe on a partly built app and when called twice. */
  private teardown(): void {
    this.cleanups.run();
  }
}
