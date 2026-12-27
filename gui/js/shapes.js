// Building blocks for the helicopter: solids, tubes, gears, lofted blades, and rods that are
// put between two moving points every frame. Three.js axes throughout.
import * as THREE from "three";

export const V = (x, y, z) => new THREE.Vector3(x, y, z);

export function mesh(geometry, material, at, parent) {
  const m = new THREE.Mesh(geometry, material);
  if (at) m.position.copy(at);
  parent?.add(m);
  return m;
}

export function canvasTexture(width, height, draw) {
  const canvas = document.createElement("canvas");
  canvas.width = width;
  canvas.height = height;
  draw(canvas.getContext("2d"), width, height);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  return texture;
}

export const box = (w, h, d) => new THREE.BoxGeometry(w, h, d);

// A cylinder along x, y or z.
export function cylinder(radius, length, axis = "y", segments = 24, top = radius) {
  const g = new THREE.CylinderGeometry(top, radius, length, segments);
  if (axis === "x") g.rotateZ(-Math.PI / 2);
  if (axis === "z") g.rotateX(Math.PI / 2);
  return g;
}

export function ring(outer, inner, height, segments = 40) {      // about y
  const shape = new THREE.Shape().absarc(0, 0, outer, 0, 2 * Math.PI);
  shape.holes.push(new THREE.Path().absarc(0, 0, inner, 0, 2 * Math.PI));
  return new THREE.ExtrudeGeometry(shape, { depth: height, bevelEnabled: false, curveSegments: segments })
    .translate(0, 0, -height / 2).rotateX(-Math.PI / 2);
}

export function tube(points, radius, segments = 40, around = 10) {
  return new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points, false, "centripetal"), segments, radius, around);
}

// A flat plate from an outline with holes, in the x-y plane, `depth` thick around z = 0.
export function plate(outline, holes, depth, bevel = 0) {
  const shape = new THREE.Shape(outline.map(([x, y]) => new THREE.Vector2(x, y)));
  for (const hole of holes) {
    if (typeof hole[0] === "number") {
      const [x, y, r] = hole;
      shape.holes.push(new THREE.Path().absarc(x, y, r, 0, 2 * Math.PI));
    } else {
      shape.holes.push(new THREE.Path(hole.map(([x, y]) => new THREE.Vector2(x, y))));
    }
  }
  return new THREE.ExtrudeGeometry(shape, {
    depth, bevelEnabled: bevel > 0, bevelSize: bevel, bevelThickness: bevel, bevelSegments: 1, curveSegments: 16,
  }).translate(0, 0, -depth / 2);
}

// A spur gear about y, with lightening holes.
export function gear(teeth, radius, height, bore, holes = 0) {
  const module = 2 * radius / teeth;
  const shape = new THREE.Shape();
  for (let i = 0; i < teeth; i++) {
    [[-0.29, -1.2], [-0.13, 0.9], [0.13, 0.9], [0.29, -1.2]].forEach(([a, h], k) => {
      const angle = (i + a) / teeth * 2 * Math.PI;
      const r = radius + h * module;
      const p = [Math.cos(angle) * r, Math.sin(angle) * r];
      if (i === 0 && k === 0) shape.moveTo(...p);
      else shape.lineTo(...p);
    });
  }
  shape.closePath();
  shape.holes.push(new THREE.Path().absarc(0, 0, bore, 0, 2 * Math.PI));
  for (let i = 0; i < holes; i++) {
    const a = i / holes * 2 * Math.PI;
    shape.holes.push(new THREE.Path().absarc(Math.cos(a) * radius * 0.63, Math.sin(a) * radius * 0.63, radius * 0.19, 0, 2 * Math.PI));
  }
  return new THREE.ExtrudeGeometry(shape, { depth: height, bevelEnabled: false, curveSegments: 14 })
    .translate(0, 0, -height / 2).rotateX(-Math.PI / 2);
}

// Skin over rows of points; u along each row, v from the first row to the last.
export function loft(rows) {
  const position = [];
  const uv = [];
  const index = [];
  const n = rows[0].length;
  rows.forEach((row, r) => row.forEach((p, i) => {
    position.push(p.x, p.y, p.z);
    uv.push(i / (n - 1), r / (rows.length - 1));
    if (r + 1 < rows.length && i + 1 < n) {
      const a = r * n + i;
      index.push(a, a + 1, a + n, a + 1, a + n + 1, a + n);
    }
  }));
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(position, 3));
  geometry.setAttribute("uv", new THREE.Float32BufferAttribute(uv, 2));
  geometry.setIndex(index);
  geometry.computeVertexNormals();
  return geometry;
}

// A rotor blade along -z, leading edge towards +x, turning about its quarter chord: a
// symmetrical NACA 0012 with a rounded root and a swept-back tip.
export function blade(root, tip, chord, thickness = 0.12) {
  const half = (c) => 5 * thickness * (0.2969 * Math.sqrt(c) - 0.126 * c - 0.3516 * c ** 2 + 0.2843 * c ** 3 - 0.1036 * c ** 4);
  const steps = 14;
  const profile = [];
  for (let i = -steps; i <= steps; i++) {
    const c = (i / steps) ** 2;                    // fine at the nose; under side first
    profile.push([c, (i < 0 ? -1 : 1) * half(c)]);
  }
  const length = tip - root;
  const at = [[0, 0.45, 0.10], [0.012, 0.72, 0.04], [0.04, 1, 0], [0.5, 1, 0], [0.955, 1, 0], [0.98, 0.93, 0.03], [0.994, 0.75, 0.12], [1, 0.45, 0.32]];
  const geometry = loft(at.map(([s, size, sweep]) => profile.map(([c, t]) =>
    V((0.25 - sweep - c * size) * chord, t * chord * Math.min(1, size + 0.1), -(root + s * length)))));
  // The rows crowd at the ends: v by the length, not by the row, or the paint crowds there too.
  const uv = geometry.attributes.uv;
  for (let i = 0; i < uv.count; i++) uv.setY(i, at[Math.floor(i / profile.length)][0]);
  return geometry;
}

// One mesh per material instead of one per part, for every group on its own: what turns or
// tilts together stays together. Meshes in `alone` (moved or hidden one by one) are left out.
export function mergeParts(group, alone) {
  const byMaterial = new Map();
  const collect = (object, matrix) => {
    for (const child of [...object.children]) {
      if (!child.isMesh) {
        if (!child.userData.link) mergeParts(child, alone);
        continue;
      }
      if (alone.has(child) || child.isInstancedMesh || Array.isArray(child.material)) continue;
      child.updateMatrix();
      const place = matrix.clone().multiply(child.matrix);
      if (!byMaterial.has(child.material)) byMaterial.set(child.material, []);
      byMaterial.get(child.material).push([child.geometry, place]);
      collect(child, place);
      object.remove(child);
    }
  };
  collect(group, new THREE.Matrix4());
  for (const [material, parts] of byMaterial) {
    const geometries = parts.map(([g, place]) => (g.index ? g.toNonIndexed() : g.clone()).applyMatrix4(place));
    const merged = new THREE.BufferGeometry();
    for (const [name, size] of [["position", 3], ["normal", 3], ["uv", 2]]) {
      const all = new Float32Array(geometries.reduce((n, g) => n + g.attributes[name].array.length, 0));
      let at = 0;
      for (const g of geometries) {
        all.set(g.attributes[name].array, at);
        at += g.attributes[name].array.length;
      }
      merged.setAttribute(name, new THREE.BufferAttribute(all, size));
    }
    mesh(merged, material, null, group);
  }
}

// A rod with a ball link at each end, laid between two points that move.
export class Link {
  constructor(parent, radius, rod, end) {
    this.object = new THREE.Group();
    this.rod = mesh(new THREE.CylinderGeometry(radius, radius, 1, 10), rod, null, this.object);
    this.ends = [0, 1].map(() => mesh(new THREE.CylinderGeometry(radius * 2, radius * 2.4, radius * 7, 10), end, null, this.object));
    this.object.userData.link = true;
    parent.add(this.object);
  }

  set(a, b) {
    const d = b.clone().sub(a);
    const length = d.length();
    this.object.position.copy(a).addScaledVector(d, 0.5);
    this.object.quaternion.setFromUnitVectors(Link.up, d.divideScalar(length));
    this.rod.scale.y = length;
    this.ends[0].position.y = -length / 2 + this.rod.geometry.parameters.radiusTop * 2.5;
    this.ends[1].position.y = -this.ends[0].position.y;
  }
}
Link.up = V(0, 1, 0);
