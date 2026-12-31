import { onDevice } from '../service/modeling_transport.ts';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

import { sameElement, type ElementReference, type Preview } from '../service/vehicle_modeling_service_protocol.ts';
import type { VisualGeometry } from '../service/vehicle_modeling_service_protocol.ts';
import type { RecordedScene, RecordedSceneFrame } from '../service/recorded_scene.ts';
import { RecordedSceneDrawing } from './recorded_scene_drawing.ts';
import { SweptPathDrawing } from './swept_profile_meshes.ts';
import { buildGroundGrid, disposeGroundGrid } from './track_plane_grid_with_forward_arrow.ts';
import { viewPlacement, type ViewPreset } from './vehicle_model_view_camera_presets.ts';
import { createModelPalette, viewColors } from './vehicle_model_view_colors_and_materials.ts';
import { defaultSceneDisplay, VehiclePreviewScene, type SceneDisplay } from './vehicle_preview_scene.ts';
import { WorldAxesIndicator } from './world_axes_indicator.ts';

// The 3D view: renderer, orbit camera, lights, the ground grid and the drawn
// preview, with picking. It renders only when something changed: a camera
// move, a new drawing, a highlight or a display switch.

/** A press and release closer than this, in pixels, is a click; anything longer moved the camera. */
const clickTolerancePixels = 4;
/** Picking allowance on either side of an axis line, in screen pixels at the orbit target. */
const axisPickTolerancePixels = 3;

function allBodiesMovedOnTrack(before: Preview, after: Preview): boolean {
  return before.gridFrame !== null && after.gridFrame !== null &&
    after.rigidBodies.length > 0 && before.rigidBodies.length === after.rigidBodies.length &&
    after.rigidBodies.every((body, index) => {
      const previous = before.rigidBodies[index]!;
      return sameElement(previous.element, body.element) &&
        body.originInDrawingFrameMeters.some((coordinate, axis) => coordinate !== previous.originInDrawingFrameMeters[axis]);
    });
}

export interface ViewportCallbacks {
  /** A click hit this drawing, or nothing. */
  pick: (element: ElementReference | null) => void;
  /** The text shown beside the pointer over a drawing. */
  describe: (element: ElementReference) => string;
}

export class VehicleModelViewport {
  private readonly container: HTMLElement;
  private readonly callbacks?: ViewportCallbacks;
  private readonly renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  private readonly scene = new THREE.Scene();
  private readonly worldAxes = new WorldAxesIndicator();
  private readonly camera = new THREE.PerspectiveCamera(30, 1, 0.05, 2000);
  private readonly controls: OrbitControls;
  private readonly palette = createModelPalette();
  private readonly path = new SweptPathDrawing(this.palette);
  private readonly environment: THREE.PMREMGenerator;
  private readonly environmentMap: THREE.Texture;
  private readonly resizeObserver: ResizeObserver;
  private readonly hoverLabel = document.createElement('div');
  private readonly raycaster = new THREE.Raycaster();
  private preview: VehiclePreviewScene | null = null;
  private recording: RecordedSceneDrawing | null = null;
  private grid: THREE.Group | null = null;
  private lastPreview: Preview | null = null;
  private display: SceneDisplay = defaultSceneDisplay;
  private highlighted: ElementReference | null = null;
  private needsRender = true;
  private adjustedView = false;
  private animationFrame = 0;
  private pressedAt: { x: number; y: number } | null = null;
  private hoverAt: { x: number; y: number } | null = null;
  private hoverMoved = false;

  constructor(container: HTMLElement, callbacks?: ViewportCallbacks) {
    this.container = container;
    this.callbacks = callbacks;
    this.renderer.setPixelRatio(Math.min(2, window.devicePixelRatio));
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.NeutralToneMapping;
    container.appendChild(this.renderer.domElement);
    this.hoverLabel.className = 'hover-label';
    container.appendChild(this.hoverLabel);

    this.scene.background = new THREE.Color(viewColors.background);
    this.environment = new THREE.PMREMGenerator(this.renderer);
    this.environmentMap = this.environment.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environment = this.environmentMap;
    this.scene.environmentIntensity = 0.5;
    const sun = new THREE.DirectionalLight(viewColors.light, 1.9);
    sun.position.set(-12, 30, -18);
    this.scene.add(new THREE.HemisphereLight(viewColors.light, viewColors.lightFromBelow, 1.1), sun);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.12;
    this.controls.zoomToCursor = true;
    this.controls.minDistance = 0.3;
    this.controls.maxDistance = 400;
    // Every camera move: the gliding of a drag and also a wheel zoom, which the controls apply inside the wheel event.
    this.controls.addEventListener('start', () => { this.adjustedView = true; });
    this.controls.addEventListener('change', () => {
      this.needsRender = true;
    });
    this.camera.position.set(14, 8, -14);

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(container);
    this.resize();

    const canvas = this.renderer.domElement;
    // three rebuilds its GPU state on the next render after a lost context comes back.
    canvas.addEventListener('webglcontextrestored', () => {
      this.needsRender = true;
    });
    if (callbacks) {
      canvas.addEventListener('pointerdown', this.onPointerDown);
      canvas.addEventListener('pointerup', this.onPointerUp);
      canvas.addEventListener('pointerenter', this.updateHoverPosition);
      canvas.addEventListener('pointermove', this.updateHoverPosition);
      canvas.addEventListener('pointerleave', this.clearHover);
    }
    this.loop();
  }

  /**
   * Frames a new project and refits the current direction when its first bodies appear or all bodies move.
   */
  showPreview(preview: Preview | null, visualGeometry: VisualGeometry | null, newProject: boolean): boolean {
    const frameOnOpen = newProject || this.grid === null;
    const previous = this.lastPreview;
    this.lastPreview = preview;
    if (this.preview !== null) {
      this.scene.remove(this.preview.root);
      this.preview.dispose();
      this.preview = null;
    }
    this.path.update(preview);
    if (preview !== null) {
      const drawn = new VehiclePreviewScene(preview, visualGeometry, this.palette);
      drawn.root.add(this.path.root);
      drawn.setDisplay(this.display);
      drawn.setHighlight(this.highlighted);
      this.scene.add(drawn.root);
      this.preview = drawn;
    }
    const bounds = this.preview?.bounds() ?? null;
    if (this.grid !== null) {
      this.scene.remove(this.grid);
      disposeGroundGrid(this.grid);
      this.grid = null;
    }
    if (bounds !== null && preview !== null) {
      this.container.append(this.worldAxes.element);
      this.grid = buildGroundGrid(bounds, preview.gridFrame);
      this.scene.add(this.grid);
      if (frameOnOpen) {
        this.frameView('overview', bounds);
      } else if (previous && ((previous.rigidBodies.length === 0 && preview.rigidBodies.length > 0) ||
                              allBodiesMovedOnTrack(previous, preview))) {
        this.frameView(this.camera, bounds);
      }
    } else {
      if (this.preview) this.preview.root.visible = false;
      this.worldAxes.element.remove();
    }
    this.needsRender = true;
    return bounds !== null;
  }

  showRecording(scene: RecordedScene, frame: RecordedSceneFrame): void {
    this.recording = new RecordedSceneDrawing(scene, this.palette);
    this.scene.add(this.recording.root);
    this.recording.setFrame(frame);
    this.recording.root.updateMatrixWorld(true);
    const bounds = new THREE.Box3().setFromObject(this.recording.bodies);
    if (bounds.isEmpty()) {
      for (const body of this.recording.bodies.children) bounds.expandByPoint(body.getWorldPosition(new THREE.Vector3()));
    }
    this.grid = buildGroundGrid(bounds, null);
    this.scene.add(this.grid);
    this.container.append(this.worldAxes.element);
    this.frameView('overview', bounds);
  }

  showRecordedFrame(frame: RecordedSceneFrame): void {
    const travel = this.recording!.setFrame(frame);
    this.camera.position.add(travel);
    this.controls.target.add(travel);
    this.needsRender = true;
  }

  setDisplay(display: SceneDisplay): void {
    this.display = display;
    this.preview?.setDisplay(display);
    this.needsRender = true;
  }

  setHighlight(element: ElementReference | null): void {
    this.highlighted = element;
    this.preview?.setHighlight(element);
    this.needsRender = true;
  }

  frameView(view: ViewPreset | THREE.PerspectiveCamera, bounds = this.preview?.bounds()): void {
    if (!bounds) return;
    this.adjustedView = false;
    const placement = viewPlacement(view, bounds, this.camera.aspect);
    this.camera.position.copy(placement.position);
    this.camera.fov = placement.fov;
    this.camera.updateProjectionMatrix();
    this.controls.target.copy(placement.target);
    this.controls.update();
    this.needsRender = true;
  }

  dispose(): void {
    cancelAnimationFrame(this.animationFrame);
    this.resizeObserver.disconnect();
    this.controls.dispose();
    this.recording?.dispose();
    this.preview?.dispose();
    this.path.update(null);
    if (this.grid !== null) disposeGroundGrid(this.grid);
    this.palette.dispose();
    this.environmentMap.dispose();
    this.environment.dispose();
    this.renderer.dispose();
    this.renderer.domElement.remove();
    this.worldAxes.element.remove();
    this.hoverLabel.remove();
  }

  private resize(): void {
    const width = Math.max(1, this.container.clientWidth);
    const height = Math.max(1, this.container.clientHeight);
    // On a phone, expanding properties can halve the visible width.
    // Refit the preset, but leave a manually moved camera alone.
    const previousWidth = this.renderer.domElement.width / this.renderer.getPixelRatio();
    this.renderer.setSize(width, height, false);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    if (onDevice && !this.adjustedView && this.preview && Math.abs(previousWidth - width) > 100) {
      this.frameView(this.camera);
    }
    this.needsRender = true;
  }

  private loop = (): void => {
    this.animationFrame = requestAnimationFrame(this.loop);
    // With damping the camera keeps gliding for a while after a drag; each step is a change.
    this.controls.update();
    if (this.needsRender) {
      const drawing = this.preview ?? this.recording;
      drawing?.fitMarksToScreen(this.camera, this.renderer.domElement.height / this.renderer.getPixelRatio());
      this.renderer.render(this.scene, this.camera);
      if (drawing) this.worldAxes.orient(this.camera.matrixWorldInverse, drawing.root.matrixWorld);
    }
    if (this.hoverAt !== null && (this.needsRender || this.hoverMoved)) this.showHover(this.hoverAt);
    this.needsRender = false;
    this.hoverMoved = false;
  };

  private drawingAt(clientX: number, clientY: number): ElementReference | null {
    if (this.preview === null) return null;
    const rect = this.renderer.domElement.getBoundingClientRect();
    const pointer = new THREE.Vector2(((clientX - rect.left) / rect.width) * 2 - 1, -((clientY - rect.top) / rect.height) * 2 + 1);
    this.raycaster.setFromCamera(pointer, this.camera);
    const viewHeight = this.camera.getViewSize(this.controls.getDistance(), new THREE.Vector2()).y;
    this.raycaster.params.Line.threshold = axisPickTolerancePixels * viewHeight / rect.height;
    return this.preview.pick(this.raycaster);
  }

  private showHover(at: { x: number; y: number }): void {
    const drawing = this.drawingAt(at.x, at.y);
    this.renderer.domElement.style.cursor = drawing === null ? '' : 'pointer';
    if (drawing === null) {
      this.hoverLabel.style.display = 'none';
      return;
    }
    const rect = this.container.getBoundingClientRect();
    this.hoverLabel.textContent = this.callbacks!.describe(drawing);
    this.hoverLabel.style.display = 'block';
    // Beside the pointer, on its left where the right would run out of the view.
    const x = at.x - rect.left;
    const left = x + 14 + this.hoverLabel.offsetWidth > rect.width ? x - 14 - this.hoverLabel.offsetWidth : x + 14;
    this.hoverLabel.style.left = `${left}px`;
    this.hoverLabel.style.top = `${at.y - rect.top + 14}px`;
  }

  private onPointerDown = (event: PointerEvent): void => {
    this.pressedAt = event.button === 0 ? { x: event.clientX, y: event.clientY } : null;
    this.clearHover();
  };

  private onPointerUp = (event: PointerEvent): void => {
    this.updateHoverPosition(event);
    const pressedAt = this.pressedAt;
    this.pressedAt = null;
    if (pressedAt === null || Math.hypot(event.clientX - pressedAt.x, event.clientY - pressedAt.y) > clickTolerancePixels) return;
    this.callbacks!.pick(this.drawingAt(event.clientX, event.clientY));
  };

  private updateHoverPosition = (event: PointerEvent): void => {
    if (event.buttons !== 0) {
      this.clearHover();
      return;
    }
    this.hoverAt = { x: event.clientX, y: event.clientY };
    this.hoverMoved = true;
  };

  private clearHover = (): void => {
    this.hoverAt = null;
    this.hoverLabel.style.display = 'none';
    this.renderer.domElement.style.cursor = '';
  };
}
