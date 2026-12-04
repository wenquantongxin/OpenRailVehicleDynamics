import { Matrix4 } from 'three';
import { viewColors } from './vehicle_model_view_colors_and_materials.ts';

const svgNamespace = 'http://www.w3.org/2000/svg';

/** Orthographic directions of the drawing's world axes, independent of orbit distance and pan. */
export class WorldAxesIndicator {
  readonly element = document.createElementNS(svgNamespace, 'svg');
  private readonly viewFromDrawing = new Matrix4();
  private readonly axes = ([
    ['+X', viewColors.axisX], ['+Y', viewColors.axisY], ['+Z', viewColors.axisZ],
  ] as const).map(([name, color]) => {
    const line = document.createElementNS(svgNamespace, 'line');
    line.setAttribute('stroke', color);
    const label = document.createElementNS(svgNamespace, 'text');
    label.setAttribute('fill', color);
    label.textContent = name;
    this.element.prepend(line);
    this.element.append(label);
    return { line, label };
  });

  constructor() {
    this.element.classList.add('world-axes');
    this.element.setAttribute('viewBox', '-70 -66 140 150');
    this.element.setAttribute('role', 'img');
    this.element.setAttribute('aria-label', 'World axes 世界坐标轴');
    const caption = document.createElementNS(svgNamespace, 'text');
    caption.setAttribute('y', '75');
    caption.textContent = 'World 世界';
    this.element.append(caption);
  }

  orient(viewFromScene: Matrix4, sceneFromDrawing: Matrix4): void {
    // The first two rows give screen right and up. SVG y increases downwards.
    const basis = this.viewFromDrawing.multiplyMatrices(viewFromScene, sceneFromDrawing).elements;
    this.axes.forEach(({ line, label }, axis) => {
      const right = basis[axis * 4]!;
      const down = -basis[axis * 4 + 1]!;
      line.setAttribute('x2', String(40 * right));
      line.setAttribute('y2', String(40 * down));
      label.setAttribute('x', String(54 * right));
      label.setAttribute('y', String(54 * down));
    });
  }
}
