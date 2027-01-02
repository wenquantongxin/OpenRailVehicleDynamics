import * as THREE from 'three';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import type { PartAppearance } from '../service/vehicle_modeling_service_protocol.ts';

// Colours are sRGB, converted by three's colour management. Parts follow their
// appearance's neutral colour unless their visual definition supplies a tint.

export const viewColors = {
  background: '#f1f3f5',
  /** Neutral white light, so that the greys stay grey; the sky light fades to a cool grey below. */
  light: '#ffffff',
  lightFromBelow: '#d5dbe1',
  gridMinor: '#e4e8ec',
  gridMajor: '#d3d9df',
  /** The +x arrow and its label on the grid. */
  direction: '#5d6976',
  forceElement: '#2F6FD0',
  joint: '#7767a0',
  selection: '#3776b8',
  axisX: '#c0564a',
  axisY: '#4f9668',
  axisZ: '#4a72b8',
} as const;

/** A translucent shell whose opacity rises towards its silhouette, like an x-ray plate (from the scene viewer). */
export function createXrayMaterial(color: string, base: number, edge: number, power: number): THREE.ShaderMaterial {
  return new THREE.ShaderMaterial({
    uniforms: {
      uColor: { value: new THREE.Color(color) },
      uBase: { value: base },
      uEdge: { value: edge },
      uPower: { value: power },
    },
    vertexShader: /* glsl */ `
      varying vec3 vNormalView;
      varying vec3 vPositionView;
      void main() {
        vec4 viewPosition = modelViewMatrix * vec4(position, 1.0);
        vPositionView = viewPosition.xyz;
        vNormalView = normalize(normalMatrix * normal);
        gl_Position = projectionMatrix * viewPosition;
      }
    `,
    fragmentShader: /* glsl */ `
      uniform vec3 uColor;
      uniform float uBase;
      uniform float uEdge;
      uniform float uPower;
      varying vec3 vNormalView;
      varying vec3 vPositionView;
      void main() {
        vec3 viewDirection = normalize(-vPositionView);
        float facing = abs(dot(normalize(vNormalView), viewDirection));
        float rim = pow(1.0 - facing, uPower);
        gl_FragColor = vec4(uColor, clamp(uBase + uEdge * rim, 0.0, 1.0));
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
      }
    `,
    transparent: true,
    depthWrite: false,
  });
}

/** A matte surface: the view is flat, so nothing shines. */
function matte(color: string, extra: THREE.MeshStandardMaterialParameters = {}): THREE.MeshStandardMaterial {
  return new THREE.MeshStandardMaterial({ color, roughness: 0.85, metalness: 0, ...extra });
}

function symbol(color: string) {
  return new THREE.MeshBasicMaterial({ color, toneMapped: false, transparent: true, depthTest: false, depthWrite: false });
}

/** The two passes read the same depth left by the solid parts. Widths are in CSS pixels. */
function link(color: string, behind: boolean, linewidth = 1.8) {
  return new LineMaterial({
    color, linewidth, toneMapped: false, transparent: true,
    depthWrite: false, depthFunc: behind ? THREE.GreaterDepth : THREE.LessEqualDepth, opacity: behind ? 0.45 : 1,
  });
}

export interface ModelPalette {
  partMaterial: (part: PartAppearance, xray?: boolean) => THREE.Material;
  /** X-ray material for generated wheels. */
  ghost: THREE.Material;
  trackCenterline: THREE.LineBasicMaterial;
  sweptSurface: THREE.Material;
  wheelBody: THREE.Material;
  wheelTread: THREE.Material;
  forceElement: THREE.Material;
  joint: THREE.Material;
  rim: THREE.Material;
  forceLine: LineMaterial;
  constraintLine: LineMaterial;
  selectedLine: LineMaterial;
  hiddenForceLine: LineMaterial;
  hiddenConstraintLine: LineMaterial;
  hiddenSelectedLine: LineMaterial;
  frameDot: THREE.Material;
  /** Coloured per vertex: x red, y green, z blue. */
  frameAxes: THREE.LineBasicMaterial;
  /** A selected frame's axes, drawn over everything, so that its orientation shows even inside a part. */
  selectedFrameAxes: THREE.LineBasicMaterial;
  /** The drafting outline around a box shell. */
  shellOutline: (color?: string) => THREE.LineBasicMaterial;
  selectedPart: THREE.Material;
  selectedTranslucentPart: THREE.Material;
  /** A selected mark is drawn over everything, so it shows even inside a part. */
  selectedMark: THREE.Material;
  dispose: () => void;
}

export function createModelPalette(): ModelPalette {
  const surfaces: THREE.Material[] = [];
  function colorsOf<M extends THREE.Material>(defaultColor: string, make: (color: string) => M) {
    const byColor = new Map<string, M>();
    return (color = defaultColor): M => {
      let material = byColor.get(color);
      if (!material) {
        material = make(color);
        byColor.set(color, material);
        surfaces.push(material);
      }
      return material;
    };
  }
  const byAppearance: Record<string, (color?: string) => THREE.Material> = {
    shell: colorsOf('#8a95a0', color => createXrayMaterial(color, 0.03, 0.42, 2.6)),
    glass: colorsOf('#7d8894', color => matte(color, { transparent: true, opacity: 0.14, depthWrite: false })),
    floor: colorsOf('#e9edf0', color => matte(color, { transparent: true, opacity: 0.6, depthWrite: false })),
    structure: colorsOf('#cbd2d8', matte),
    accent: colorsOf('#a9b3bd', matte),
    dark: colorsOf('#4d5661', matte),
  };
  const ghost = colorsOf('#6f7a85', color => createXrayMaterial(color, 0.035, 0.42, 2.2));
  const shellOutline = colorsOf('#9aa4ae', color => new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.85, depthWrite: false }));
  const fixed = {
    sweptSurface: matte('#8995a0', { side: THREE.DoubleSide, flatShading: true }),
    trackCenterline: new THREE.LineBasicMaterial({ color: '#486979' }),
    wheelBody: matte('#5a646f'),
    wheelTread: matte('#8b959f'),
    forceElement: symbol(viewColors.forceElement),
    joint: symbol(viewColors.joint),
    rim: symbol('#ffffff'),
    forceLine: link(viewColors.forceElement, false),
    constraintLine: link(viewColors.joint, false),
    selectedLine: link(viewColors.selection, false, 3.5),
    hiddenForceLine: link(viewColors.forceElement, true),
    hiddenConstraintLine: link(viewColors.joint, true),
    hiddenSelectedLine: link(viewColors.selection, true, 3.5),
    frameDot: matte('#5d6976'),
    frameAxes: new THREE.LineBasicMaterial({ vertexColors: true }),
    selectedFrameAxes: new THREE.LineBasicMaterial({ vertexColors: true, depthTest: false, depthWrite: false, transparent: true }),
    selectedPart: matte(viewColors.selection, { emissive: viewColors.selection, emissiveIntensity: 0.25 }),
    selectedTranslucentPart: createXrayMaterial(viewColors.selection, 0.22, 0.65, 1.6),
    selectedMark: symbol(viewColors.selection),
  };
  return {
    ...fixed, ghost: ghost(), shellOutline,
    partMaterial({ appearance, color }, xray = false) {
      const usual = byAppearance[appearance]!(color);
      return xray && !usual.transparent ? ghost(color) : usual;
    },
    dispose: () => [...Object.values(fixed), ...surfaces].forEach(material => material.dispose()),
  };
}
