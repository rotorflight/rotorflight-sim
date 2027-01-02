// Bodies that were modelled instead of drawn here: gui/assets/helis/<shape.model>.glb, at the size
// in which the mechanics are built (fbl.js), origin on the ground below the main shaft,
// right = +x, up = +y, forward = -z. `canopy` comes off, `static` stays.
import * as THREE from "three";
import { GLTFLoader } from "../vendor/three/loaders/GLTFLoader.js";
import { V, cylinder, tube } from "./shapes.js";

const loaded = new Map();

// The body of an airframe, null if it has none or it does not load: then it is drawn.
export function loadModel({ shape }) {
  if (!shape.model) return null;
  if (!loaded.has(shape.model)) {
    loaded.set(shape.model, new GLTFLoader().loadAsync(`assets/helis/${shape.model}.glb`).then(({ scene }) => {
      scene.traverse((o) => {
        if (!o.isMesh) return;
        for (const map of [o.material.map, o.material.normalMap]) if (map) map.anisotropy = 8;
        if (o.material.name !== "decals") return;
        o.material.polygonOffset = true;               // they lie on the paint
        o.material.polygonOffsetFactor = o.material.polygonOffsetUnits = -2;
      });
      return scene;
    }).catch((error) => {
      console.error(error);
      loaded.delete(shape.model);                      // the next change of the heli tries again
      return null;
    }));
  }
  return loaded.get(shape.model);
}

// Puts the body around the mechanics of heli. `at` places a point of the airframe. Returns what
// comes off and what stays.
export function wearModel(heli, model, at) {
  const { m, frame } = heli;
  const [canopy, fixed] = ["canopy", "static"].map((name) => model.getObjectByName(name).clone());
  for (const part of [canopy, fixed]) {
    part.position.copy(at(0, 0, 0));
    heli.body.add(part);
  }
  // Under the canopy: what holds the boom, and the skids' bows through the cabin
  heli.add(cylinder(0.014, 0.300, "z", 20), m.tubeCarbon, at(-0.225, 0, 0.280));
  for (const x of [0.254, -0.036]) heli.add(tube([-0.112, -0.060, 0.060, 0.112].map((y) => at(x, y, Math.abs(y) > 0.1 ? 0.097 : 0.110)), 0.0085, 40, 12), m.plastic);
  // and the skids' tubes behind the rear bow, where the model's end
  for (const y of [-0.213, 0.213]) heli.add(cylinder(0.012, 0.110, "z", 20), m.plastic, at(-0.110, y, 0.0125));
  // The status light as the anti-collision beacon on top of the fin
  const t = frame.tail_rotor;
  const top = at(t.x + 0.006, 0, t.z + frame.lift + 0.016);
  heli.add(cylinder(0.007, 0.006, "y", 16), m.plastic, top.clone().add(V(0, 0.003, 0)));
  heli.led = heli.add(new THREE.SphereGeometry(0.0072, 14, 10), new THREE.MeshBasicMaterial({ color: "#ff3020" }), top.clone().add(V(0, 0.010, 0)));
  return [canopy, fixed];
}
