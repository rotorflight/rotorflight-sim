// A flybarless helicopter with its whole mechanics, from the airframe file that the physics is
// computed from (heli/airframes/fbl700.json): each part sits where its mass sits. The mechanics
// are built in the 700's dimensions; an airframe of another size says how much smaller it is
// (shape.scale), and the 200 has the motor under its main shaft (shape.direct_drive) and
// another one at the tail (shape.tail_motor). A scale helicopter wears a fuselage around the
// same mechanics (shape.fuselage: bo105.js, or a modelled one, shape.model: models.js), which sit
// higher in it (shape.lift).
//
// What moves, moves as on the real machine and from the firmware's own outputs: the servos
// push the swashplate up and tilt it, the links carry that to the blade grips once a turn,
// the tail servo slides the tail pitch through its rod and lever; gears, motor and tail turn
// in their ratios; the blades cone and flap as the model computes them.
//
// at(x, y, z) takes the airframe's axes (x forward of the main shaft, y right, z up from the
// ground, m) to three.js: right = +x, up = +y, forward = -z.
import * as THREE from "three";
import { buildBo105 } from "./bo105.js";
import { drawWordmark, wordmark } from "./brand.js";
import { wearModel } from "./models.js";
import { RotorDisk, hubBlur } from "./rotor.js";
import { Link, V, blade, box, canvasTexture, cylinder, gear, loft, mergeParts, mesh, plate, ring, tube } from "./shapes.js";

const YELLOW = "#ffd000";
const RED = "#e23127";
const BLACK = "#15161a";
const TAU = 2 * Math.PI;
const at = (x, y, z) => V(y, z, -x);

// The airframe in the dimensions the mechanics are built in: every length over the scale.
function atFullSize(airframe) {
  const k = 1 / airframe.shape.scale;
  const lengths = (o, names) => ({ ...o, ...Object.fromEntries(names.filter((n) => n in o).map((n) => [n, o[n] * k])) });
  const { x, y } = airframe.skids;
  const lift = (airframe.shape.lift ?? 0) * k;           // heights above the mechanics' own ground
  const lowered = (o, name) => ({ ...o, [name]: o[name] - lift });
  return {
    ...airframe,
    lift,
    main_rotor: lowered(lengths(airframe.main_rotor, ["radius", "root", "chord", "hub_z"]), "hub_z"),
    tail_rotor: lowered(lengths(airframe.tail_rotor, ["radius", "root", "chord", "x", "y", "z"]), "z"),
    skids: { x: x.map((v) => v * k), y: y * k },
    parts: airframe.parts.map((p) => ({ ...p, at: p.at.map((v, i) => v * k - (i === 2 ? lift : 0)), size: p.size.map((v) => v * k) })),
  };
}

const PITCH_ARM = 0.026;            // grip axis to its ball: also swash travel per radian of pitch
const SWASH_Z = 0.300;              // the plate's height at zero pitch
const SWASH_INNER = 0.037;          // shaft to the servo links' balls
const SWASH_OUTER = 0.032;          // shaft to the pitch links' balls
const HORN = 0.018;
const TAIL_ARM = 0.012;

function materials(boom) {
  const standard = (color, roughness, metalness = 0, more = {}) => new THREE.MeshStandardMaterial({ color, roughness, metalness, ...more });
  const weave = canvasTexture(64, 64, (c) => {
    c.fillStyle = "#1c1d21";
    c.fillRect(0, 0, 64, 64);
    for (let y = 0; y < 4; y++) {
      for (let x = 0; x < 4; x++) {
        c.fillStyle = (x + y) % 2 ? "#2d2f35" : "#121316";
        c.fillRect(x * 16, y * 16, 15, 15);
      }
    }
  });
  weave.wrapS = weave.wrapT = THREE.RepeatWrapping;
  weave.repeat.set(55, 55);          // extruded plates have their uv in metres
  const clear = { clearcoat: 1, clearcoatRoughness: 0.12 };
  return {
    carbon: new THREE.MeshPhysicalMaterial({ map: weave, roughness: 0.45, ...clear }),
    tubeCarbon: new THREE.MeshPhysicalMaterial({ color: "#1b1c20", roughness: 0.4, ...clear }),
    aluminium: standard("#d5d9de", 0.28, 0.9),
    anodised: standard("#23262c", 0.35, 0.75),
    accent: standard("#1a63c9", 0.3, 0.8),
    steel: standard("#a9aeb5", 0.22, 1),
    brass: standard("#c8a24a", 0.3, 0.9),
    plastic: standard("#1a1b1e", 0.65),
    gear: standard("#f1efe6", 0.55),
    copper: standard("#b4672e", 0.4, 0.8),
    magnet: standard("#54585f", 0.4, 0.6),
    red: standard("#c81e1e", 0.55),
    black: standard("#101114", 0.6),
    white: standard("#f2f2ee", 0.5),
    boom: new THREE.MeshPhysicalMaterial({ color: boom, roughness: 0.35, ...clear }),
    skid: new THREE.MeshPhysicalMaterial({ color: "#f4f5f6", roughness: 0.35, ...clear }),
    led: new THREE.MeshBasicMaterial({ color: "#35ff6a" }),
  };
}

const label = (width, height, draw, more = {}) =>
  new THREE.MeshStandardMaterial({ map: canvasTexture(width, height, draw), roughness: 0.45, ...more });

function text(c, string, x, y, size, color, align = "center", weight = "bold") {
  c.fillStyle = color;
  c.font = `${weight} ${size}px "Segoe UI", sans-serif`;
  c.textAlign = align;
  c.textBaseline = "middle";
  c.fillText(string, x, y);
}

export class FblHeli {
  // model: the body from models.js, if the airframe has one
  constructor(config, model = null) {
    this.config = config;
    this.frame = atFullSize(config.airframe);
    this.shape = config.airframe.shape;
    this.wide = this.shape.direct_drive ? 0.047 : 0.029;      // main shaft to a side plate
    this.object = new THREE.Group();             // origin at the centre of gravity
    this.body = new THREE.Group();               // origin on the ground under the main shaft
    this.object.add(this.body);
    this.body.scale.setScalar(config.scale * this.shape.scale);
    const [cx, cy, cz] = config.cg;              // the flown heli's own, in its own metres
    const lift = this.frame.lift * this.body.scale.y;
    this.body.position.copy(at(-cx, -cy, lift - cz));
    const { x, y } = config.airframe.skids;
    this.skidPoints = x.flatMap((along) => [-y, y].map((right) => at(along * config.scale - cx, right * config.scale - cy, -cz)));
    this.m = materials(this.shape.colors[0]);
    this.blades = config.blades;
    this.angle = Math.PI / 2;                    // blades across: how a heli is parked
    this.tailAngle = 0;
    this.motorAngle = 0;
    this.next = new THREE.Quaternion();
    this.corner = new THREE.Vector3();

    this.buildFrame();
    this.buildDrive();
    this.buildElectronics();
    this.buildServos();
    this.buildHead();
    this.buildTail();
    const inFuselage = (x, y, z) => at(x, y, z - this.frame.lift);
    const modelled = model ? wearModel(this, model, inFuselage) : [];
    if (model) [this.canopy] = modelled;
    else if (this.shape.fuselage) this.canopy = buildBo105(this, inFuselage);
    else {
      this.buildSkids();
      this.buildCanopy();
    }
    mergeParts(this.body, new Set([this.tubeGear, this.led, this.canopy, this.disk.mesh, this.tailDisk.mesh, ...modelled]));
    this.rotorDisks = [this.disk, this.tailDisk];
    const painted = (material) => {
      const found = [];
      this.object.traverse((o) => { if (o.material === material) found.push(o); });
      return found;
    };
    this.mainBlades = painted(this.bladeMaterial);
    this.tailBlades = painted(this.tailBlade);
    this.object.traverse((o) => {
      if (o.isMesh && !(o.material.transparent && !o.material.depthWrite)) o.castShadow = o.receiveShadow = true;
    });
    this.buildHubBlur();
  }

  // What turns with the blades and blurs like them. These parts get materials of their own:
  // the same aluminium stays solid elsewhere.
  buildHubBlur() {
    const own = (groups) => {
      const copies = new Map();
      const parts = [];
      for (const group of groups) {
        group.traverse((o) => {
          if (!o.isMesh || o.material === this.bladeMaterial || o.material === this.tailBlade) return;
          if (!copies.has(o.material)) copies.set(o.material, Object.assign(o.material.clone(), { transparent: true }));
          o.material = copies.get(o.material);
          parts.push(o);
        });
      }
      return { materials: [...copies.values()], parts };
    };
    const [dark, blue] = ["#1b1e23", "#123f8a"];
    const mr = this.frame.main_rotor;
    this.hub = own([...this.arms.map(({ arm }) => arm), ...this.drivers.map(({ side }) => side)]);
    this.hub.blur = hubBlur([[0.013, 0.009, 0.020, dark], [0.033, 0.009, 0.020, dark], [0.037, 0.0115, 0.023, dark], [0.0385, 0.0122, 0.024, blue],
      [0.0425, 0.0122, 0.024, blue], [0.044, 0.0115, 0.023, dark], [mr.root - 0.013, 0.001, 0.024, dark]], this.blades);
    this.head.add(this.hub.blur);
    if (this.shape.tail_motor) return;
    const t = this.frame.tail_rotor;
    this.tailHub = own(this.tailGrips.map(({ arm }) => arm));
    this.tailHub.blur = hubBlur([[0.007, 0.006, 0.012, dark], [0.024, 0.006, 0.012, dark], [t.root + 0.008, 0.006, 0.012, dark]], 2);
    this.tailHub.blur.rotation.z = Math.PI / 2;
    this.tailHub.blur.position.x = t.y;
    this.tail.add(this.tailHub.blur);
  }

  part(name) {
    return this.frame.parts.find((p) => p.name === name).at;
  }

  size(name) {
    return this.frame.parts.find((p) => p.name === name).size;
  }

  // The graphics card keeps its copies until it is told.
  dispose() {
    this.object.traverse((o) => {
      if (!o.isMesh) return;
      o.geometry.dispose();
      for (const material of [o.material].flat()) {
        for (const value of Object.values(material)) if (value?.isTexture) value.dispose();
        material.dispose();
      }
      o.dispose?.();
    });
  }

  add(geometry, material, position, parent = this.body) {
    return mesh(geometry, material, position, parent);
  }

  // Cap screws, all in one draw call. spots: [position, axis]
  screws(spots, radius = 0.0021) {
    const geometry = cylinder(radius, 0.0022, "y", 10);
    const many = new THREE.InstancedMesh(geometry, this.m.steel, spots.length);
    const matrix = new THREE.Matrix4();
    const q = new THREE.Quaternion();
    spots.forEach(([p, axis], i) => many.setMatrixAt(i, matrix.compose(p, q.setFromUnitVectors(Link.up, axis), V(1, 1, 1))));
    this.body.add(many);
  }

  buildFrame() {
    const m = this.m;
    // Side plates: x forward, y up; the holes save weight and show the mechanics.
    const outline = [[0.300, 0.078], [0.306, 0.092], [0.285, 0.112], [0.262, 0.176], [0.250, 0.192], [0.122, 0.192],
      [0.112, 0.222], [0.052, 0.226], [0.046, 0.256], [-0.072, 0.256], [-0.080, 0.222], [-0.128, 0.216], [-0.136, 0.206],
      [-0.136, 0.136], [-0.124, 0.124], [-0.066, 0.110], [-0.058, 0.078]];
    const holes = [
      [[0.255, 0.092], [0.270, 0.098], [0.246, 0.165], [0.205, 0.165], [0.190, 0.092]],
      [[0.172, 0.092], [0.186, 0.165], [0.120, 0.165], [0.108, 0.092]],
      [[0.090, 0.092], [0.100, 0.160], [0.076, 0.164], [0.030, 0.150], [0.022, 0.092]],
      [[0.004, 0.092], [0.010, 0.140], [-0.020, 0.150], [-0.048, 0.128], [-0.042, 0.092]],
      [[-0.080, 0.176], [-0.080, 0.212], [-0.030, 0.216], [-0.026, 0.178]],
      [0.0, 0.236, 0.0075], [-0.112, 0.176, 0.006], [0.078, 0.206, 0.007],
    ];
    const side = plate(outline, holes, 0.002, 0.0004).rotateY(Math.PI / 2);
    const inside = 2 * this.wide - 0.002;
    for (const y of [-this.wide, this.wide]) this.add(side, m.carbon, at(0, y, 0));
    // Battery tray, motor mount, bearing blocks, spacers
    this.add(box(inside + 0.002, 0.002, 0.345), m.carbon, at(0.128, 0, 0.0775));
    if (!this.shape.direct_drive) this.add(box(inside, 0.004, 0.086), m.anodised, at(0.080, 0, 0.2085));
    for (const z of [0.2045, 0.246]) {
      const block = this.add(box(inside - 0.001, 0.012, 0.030), m.anodised, at(0, 0, z));
      this.add(ring(0.0125, 0.006, 0.014), m.accent, null, block);
    }
    const spacers = [[0.285, 0.088], [0.255, 0.182], [0.140, 0.182], [-0.050, 0.086], [-0.128, 0.130], [-0.128, 0.210], [-0.066, 0.248], [0.040, 0.250]];
    for (const [x, z] of spacers) this.add(cylinder(0.0035, inside, "x", 14), m.accent, at(x, 0, z));
    const screws = [];
    for (const [x, z] of [...spacers, [0.012, 0.2045], [-0.012, 0.2045], [0.012, 0.246], [-0.012, 0.246], [0.050, 0.2085], [0.110, 0.2085],
      [-0.100, 0.205], [-0.124, 0.187]]) {
      for (const s of [-1, 1]) screws.push([at(x, s * (this.wide + 0.0022), z), V(s, 0, 0)]);
    }
    this.screws(screws);
  }

  buildDrive() {
    const m = this.m;
    if (this.shape.direct_drive) return this.buildDirectDrive();
    const { main_teeth: teeth, pinion_teeth: pinionTeeth } = this.frame.drive;
    const [gx, , gz] = this.part("main gear");
    const [mx, , mz] = this.part("motor");
    const mainRadius = (mx - gx) * teeth / (teeth + pinionTeeth);     // the two just meet
    const pinionRadius = mainRadius * pinionTeeth / teeth;

    // Everything on the main shaft turns together: shaft, one-way bearing, main gear
    this.shaft = new THREE.Group();
    this.body.add(this.shaft);
    const hub = this.frame.main_rotor.hub_z;
    this.add(cylinder(0.006, hub - 0.168, "y", 24), m.steel, at(0, 0, (hub + 0.168) / 2), this.shaft);
    this.add(ring(0.011, 0.006, 0.006), m.aluminium, at(0, 0, 0.256), this.shaft);
    this.add(gear(teeth, mainRadius, 0.010, 0.017, 6), m.gear, at(0, 0, gz), this.shaft);
    this.add(cylinder(0.019, 0.013, "y", 32), m.accent, at(0, 0, gz), this.shaft);
    for (let i = 0; i < 6; i++) {
      const a = i / 6 * TAU;
      this.add(cylinder(0.0017, 0.003, "y", 8), m.steel, at(0.0145 * Math.cos(a), 0.0145 * Math.sin(a), gz + 0.007), this.shaft);
    }
    // Bevel gears to the torque tube
    this.add(cylinder(0.030, 0.006, "y", 40, 0.024), m.gear, at(0, 0, gz - 0.009), this.shaft);
    this.tubeGear = this.add(cylinder(0.014, 0.010, "z", 24, 0.009), m.gear, at(-0.040, 0, gz + 0.004));

    // Outrunner: standing base and windings, turning bell with magnets and cooling slots
    const motor = this.add(cylinder(0.024, 0.008, "y", 36), m.anodised, at(mx, 0, mz - 0.028));
    for (let i = 0; i < 12; i++) {
      const a = i / 12 * TAU;
      this.add(cylinder(0.0042, 0.034, "y", 8), m.copper, V(0.017 * Math.cos(a), 0.024, 0.017 * Math.sin(a)), motor);
    }
    this.bell = new THREE.Group();
    this.bell.position.copy(at(mx, 0, mz));
    this.body.add(this.bell);
    this.add(ring(0.0268, 0.0225, 0.036, 48), m.anodised, V(0, 0.001, 0), this.bell);
    this.add(ring(0.0270, 0.0262, 0.004, 48), m.accent, V(0, 0.012, 0), this.bell);
    this.add(cylinder(0.007, 0.010, "y", 20), m.anodised, V(0, 0.025, 0), this.bell);
    for (let i = 0; i < 8; i++) {
      const spoke = this.add(box(0.021, 0.005, 0.005), m.anodised, null, this.bell);
      const a = i / 8 * TAU;
      spoke.position.set(0.0145 * Math.cos(a), 0.0215, 0.0145 * Math.sin(a));
      spoke.rotation.y = -a;
    }
    this.add(cylinder(0.0030, 0.090, "y", 14), m.steel, V(0, gz - mz + 0.036, 0), this.bell);
    this.add(gear(pinionTeeth, pinionRadius, 0.016, 0.003), m.brass, V(0, gz - mz, 0), this.bell);
  }

  // A flat outrunner whose bell carries the main shaft.
  buildDirectDrive() {
    const m = this.m;
    const [, , mz] = this.part("motor");
    const [width, , height] = this.size("motor");
    const r = width / 2;
    const hub = this.frame.main_rotor.hub_z;
    this.shaft = new THREE.Group();
    this.body.add(this.shaft);
    this.add(cylinder(0.006, hub - mz, "y", 24), m.steel, at(0, 0, (hub + mz) / 2), this.shaft);
    this.add(ring(0.011, 0.006, 0.006), m.aluminium, at(0, 0, 0.256), this.shaft);
    const base = this.add(cylinder(r * 0.8, 0.006, "y", 40), m.anodised, at(0, 0, mz + height / 2 + 0.003));
    this.add(box(2 * this.wide - 0.003, 0.005, 0.040), m.anodised, V(0, 0.005, 0), base);
    for (let i = 0; i < 12; i++) {
      const a = i / 12 * TAU;
      this.add(cylinder(0.006, height * 0.8, "y", 8), m.copper, at(0.68 * r * Math.cos(a), 0.68 * r * Math.sin(a), mz + 0.002));
    }
    this.bell = new THREE.Group();
    this.bell.position.copy(at(0, 0, mz));
    this.body.add(this.bell);
    this.add(ring(r, r * 0.86, height * 0.8, 56), m.anodised, null, this.bell);
    this.add(ring(r * 1.004, r * 0.96, 0.005, 56), m.accent, V(0, 0.008, 0), this.bell);
    this.add(cylinder(0.012, 0.012, "y", 20), m.anodised, V(0, -height * 0.36, 0), this.bell);
    for (let i = 0; i < 7; i++) {
      const spoke = this.add(box(r * 0.8, 0.005, 0.007), m.anodised, null, this.bell);
      const a = i / 7 * TAU;
      spoke.position.set(0.53 * r * Math.cos(a), -height * 0.38, 0.53 * r * Math.sin(a));
      spoke.rotation.y = -a;
    }
  }

  wire(points, color, radius = 0.0014) {
    this.add(tube(points.map((p) => at(...p)), radius, 30, 8), this.m[color]);
  }

  buildElectronics() {
    const m = this.m;
    const [bx, , bz] = this.part("battery");
    const { cells, capacity_ah: ah } = this.frame.battery;
    const [long, wide, high] = this.size("battery");
    const sticks = cells > 6 ? 2 : 1;              // a 12S pack is two 6S ones on top of each other
    const each = cells / sticks;
    const pack = label(1024, 320, (c, w, h) => {
      c.fillStyle = "#1a1d24";
      c.fillRect(0, 0, w, h);
      c.fillStyle = YELLOW;
      c.fillRect(0, h * 0.78, w, h * 0.10);
      text(c, `${each}S  ${Math.round(ah * 1000)} mAh`, w * 0.36, h * 0.30, 96, "#ffffff");
      text(c, `${(each * 3.7).toFixed(1)} V  LiPo`, w * 0.36, h * 0.58, 56, "#b9c3cf");
      text(c, "70C", w * 0.83, h * 0.42, 130, YELLOW);
    });
    const [w, h, l] = [Math.min(wide - 0.006, 2 * this.wide - 0.008), high / sticks - 0.0015, long - 0.002];
    for (let i = 0; i < sticks; i++) {
      const stick = this.add(box(w, h, l), [pack, pack, m.black, m.black, m.black, m.black], at(bx, 0, bz + (i - (sticks - 1) / 2) * 0.0456));
      if (sticks > 1) this.add(box(w - 0.006, 0.002, l - 0.008), m.black, V(0, (i || -1) * 0.0225, 0), stick);
    }
    for (const s of [-1, 1]) this.add(box(w + 0.0045, high + 0.0025, 0.018), m.plastic, at(bx + s * 0.28 * long, 0, bz));     // straps

    const [ex, , ez] = this.part("esc");
    const esc = this.add(box(0.046, 0.022, 0.088), label(512, 256, (c, w, h) => {
      c.fillStyle = "#20242b";
      c.fillRect(0, 0, w, h);
      text(c, cells > 6 ? "ESC 160A HV" : cells > 4 ? "ESC 80A" : "ESC 30A", w / 2, h * 0.4, 62, "#ffffff");
      text(c, cells > 6 ? "6-14S  BEC" : cells > 4 ? "3-6S  BEC" : "2-4S  BEC", w / 2, h * 0.7, 40, "#9fb0c4");
    }), at(ex, 0, ez - 0.004));
    for (let i = 0; i < 11; i++) this.add(box(0.0015, 0.010, 0.084), m.accent, V(-0.021 + i * 0.0042, 0.016, 0), esc);
    if (!this.shape.direct_drive) for (const [i, y] of [-0.012, 0, 0.012].entries()) {
      this.wire([[ex - 0.045, y, ez], [0.140, y * 1.2, ez + 0.004], [0.118, y * 1.1, 0.224], [0.098, y, 0.216]], ["red", "black", "white"][i], 0.0021);
    }
    this.wire([[ex + 0.044, 0.010, ez - 0.006], [0.272, 0.014, 0.196], [0.292, 0.012, 0.166], [0.284, 0.008, 0.150]], "red", 0.0024);
    this.wire([[ex + 0.044, -0.010, ez - 0.006], [0.274, -0.014, 0.194], [0.294, -0.012, 0.162], [0.284, -0.008, 0.146]], "black", 0.0024);

    // The flybarless unit on its foam pad behind the main shaft
    const [fx, , fz] = this.part("flybarless unit");
    this.add(box(0.034, 0.002, 0.056), m.carbon, at(fx, 0, fz - 0.009));
    this.add(box(0.026, 0.002, 0.042), m.white, at(fx, 0, fz - 0.007));
    const top = label(512, 320, (c, w, h) => {
      c.fillStyle = "#121418";
      c.fillRect(0, 0, w, h);
      drawWordmark(c, wordmark.colours, w / 2, h * 0.36, w * 0.88);
      text(c, "FBL", w / 2, h * 0.68, 84, YELLOW);
    });
    top.map.center.set(0.5, 0.5);
    top.map.rotation = Math.PI / 2;
    this.add(box(0.028, 0.012, 0.048), [m.anodised, m.anodised, top, m.anodised, m.anodised, m.anodised], at(fx, 0, fz));
    this.led = this.add(new THREE.SphereGeometry(0.0016, 10, 8), m.led, at(fx + 0.019, 0.009, fz + 0.0065));
    for (const [i, color] of ["black", "red", "white", "black"].entries()) {
      const y = -0.009 + i * 0.006;
      this.wire([[fx + 0.024, y, fz], [fx + 0.040, y, fz + 0.012], [-0.030, y * 1.6, 0.160], [-0.040, y, 0.216]], color, 0.0009);
    }
    // Receiver with its two antennas
    this.add(box(0.020, 0.009, 0.030), m.plastic, at(-0.108, 0.012, 0.128));
    for (const s of [-1, 1]) this.wire([[-0.120, 0.012, 0.128], [-0.140, 0.020 * s, 0.120], [-0.170, 0.050 * s, 0.112]], "white", 0.0006);
  }

  // A servo with its output shaft across the heli (three.js x). Returns the horn, which turns.
  servo(position, outside, long, name) {
    const m = this.m;
    const body = new THREE.Group();
    body.position.copy(position);
    this.body.add(body);
    const [h, d] = long === "z" ? [0.036, 0.018] : [0.018, 0.036];
    this.add(box(0.018, h, d), label(256, 128, (c, w, k) => {
      c.fillStyle = "#1c5fc4";
      c.fillRect(0, 0, w, k);
      text(c, name, w / 2, k / 2, 44, "#ffffff");
    }, { metalness: 0.5 }), null, body);
    this.add(box(0.005, h, d), m.black, V(outside * 0.0112, 0, 0), body);
    this.add(box(0.004, h, d), m.black, V(-outside * 0.0108, 0, 0), body);
    const lug = long === "z" ? [0.002, 0.052, 0.018] : [0.002, 0.018, 0.052];
    this.add(box(...lug), m.black, V(outside * 0.0085, 0, 0), body);
    const horn = new THREE.Group();
    horn.position.set(outside * 0.0155, 0, 0);
    body.add(horn);
    this.add(cylinder(0.0042, 0.005, "x", 18), m.aluminium, null, horn);
    return horn;
  }

  hornArm(horn, direction) {          // towards the heli's nose (+1) or tail (-1)
    const arm = this.add(box(0.003, 0.0055, HORN), this.m.aluminium, V(0, 0, -direction * HORN / 2), horn);
    this.add(new THREE.SphereGeometry(0.0024, 12, 10), this.m.steel, V(0, 0, -direction * HORN / 2), arm);
  }

  buildServos() {
    // 120 deg swash: one servo behind the shaft, two in front, their horns below the balls
    this.cyclic = [["servo rear", Math.PI, 1, 1], ["servo right", Math.PI / 3, -1, 1], ["servo left", -Math.PI / 3, -1, -1]]
      .map(([name, phi, direction, outside]) => {
        const horn = this.servo(at(...this.part(name)), outside, "z", "HV CYCLIC");
        this.hornArm(horn, direction);
        return { phi, direction, horn, link: new Link(this.body, 0.0013, this.m.steel, this.m.plastic) };
      });
    if (this.shape.tail_motor) return;
    this.tailServo = this.servo(at(...this.part("tail servo")), -1, "y", "HV TAIL");
    const arm = this.add(box(0.003, HORN, 0.0055), this.m.aluminium, V(0, HORN / 2, 0), this.tailServo);
    this.add(new THREE.SphereGeometry(0.0024, 12, 10), this.m.steel, V(0, HORN / 2, 0), arm);
  }

  buildHead() {
    const m = this.m;
    const mr = this.frame.main_rotor;

    // Swashplate: the standing inner part and the turning outer part, tilting together
    this.swash = new THREE.Group();
    this.body.add(this.swash);
    this.add(ring(0.026, 0.0095, 0.008), m.anodised, V(0, -0.004, 0), this.swash);
    this.add(new THREE.SphereGeometry(0.0098, 24, 16), m.steel, null, this.swash);
    for (const { phi } of this.cyclic) {
      const arm = this.add(box(0.007, 0.006, 0.016), m.anodised, V(Math.sin(phi) * 0.029, -0.004, -Math.cos(phi) * 0.029), this.swash);
      arm.rotation.y = -phi;
      this.add(new THREE.SphereGeometry(0.0026, 14, 10), m.steel, V(Math.sin(phi) * SWASH_INNER, -0.004, -Math.cos(phi) * SWASH_INNER), this.swash);
    }
    // Anti-rotation pin in its slotted guide on the frame
    this.add(cylinder(0.0016, 0.022, "x", 10), m.steel, V(-0.036, -0.004, 0), this.swash);
    for (const x of [-0.0035, 0.0035]) this.add(box(0.004, 0.068, 0.0025), m.anodised, at(x, -0.043, 0.288));
    this.add(box(0.016, 0.006, 0.010), m.anodised, at(0, -0.037, 0.253));
    this.outer = new THREE.Group();
    this.swash.add(this.outer);
    this.add(ring(0.0265, 0.0215, 0.008), m.accent, V(0, 0.005, 0), this.outer);

    // The head: everything that turns with the shaft above the swashplate. `arms` hold one
    // blade each, built pointing at the nose: -z out along the blade, +x its leading edge.
    this.head = new THREE.Group();
    this.head.position.copy(at(0, 0, mr.hub_z));
    this.body.add(this.head);
    this.add(cylinder(0.011, 0.040, "y", 24), m.anodised, V(0, -0.012, 0), this.head);
    this.add(cylinder(0.013, 0.005, "y", 24, 0.009), m.accent, V(0, 0.016, 0), this.head);
    this.add(new THREE.SphereGeometry(0.007, 18, 10, 0, TAU, 0, Math.PI / 2), m.aluminium, V(0, 0.0185, 0), this.head);
    const [skin, weave, tip, band, mark] = this.shape.blade_colors ?? ["#1b1c20", "#2b2d33", "#ffffff", RED, YELLOW];
    this.bladeMaterial = label(1024, 128, (c, w, h) => {              // u across the chord, v root to tip
      c.fillStyle = skin;
      c.fillRect(0, 0, w, h);
      c.fillStyle = tip;
      c.fillRect(0, 0, w, h * 0.06);                                  // white tip,
      c.fillStyle = band;
      c.fillRect(0, h * 0.06, w, h * 0.04);                           // red band
      c.fillStyle = weave;
      for (let i = 0; i < 40; i++) c.fillRect(0, h * (0.12 + i * 0.022), w, h * 0.003);
      c.fillStyle = mark;
      c.fillRect(0, h * 0.78, w, h * 0.006);
    }, { roughness: 0.3, side: THREE.DoubleSide, transparent: true, forceSinglePass: true });
    this.arms = Array.from({ length: this.blades }, (_, i) => {
      const arm = new THREE.Group();
      arm.rotation.y = -i / this.blades * TAU;
      this.head.add(arm);
      this.add(box(0.020, 0.018, 0.030), m.anodised, V(0, 0, -0.016), arm);          // yoke
      const flap = new THREE.Group();
      arm.add(flap);
      const grip = new THREE.Group();
      flap.add(grip);
      this.add(cylinder(0.004, 0.030, "z", 16), m.steel, V(0, 0, -0.034), flap);     // spindle
      this.add(cylinder(0.0085, 0.004, "z", 20), m.black, V(0, 0, -0.033), flap);    // damper
      this.add(cylinder(0.0115, 0.040, "z", 28), m.anodised, V(0, 0, -0.057), grip);
      this.add(cylinder(0.0122, 0.004, "z", 28), m.accent, V(0, 0, -0.040), grip);
      for (const y of [-0.0085, 0.0085]) this.add(box(0.024, 0.005, 0.046), m.anodised, V(-0.002, y, -0.097), grip);
      this.add(cylinder(0.0025, 0.028, "y", 14), m.steel, V(0, 0, -mr.root), grip);   // blade bolt
      this.add(cylinder(0.0045, 0.003, "y", 6), m.steel, V(0, 0.0125, -mr.root), grip);
      this.add(box(PITCH_ARM, 0.006, 0.010), m.accent, V(PITCH_ARM / 2 + 0.004, 0, -0.046), grip);
      this.add(new THREE.SphereGeometry(0.0026, 14, 10), m.steel, V(PITCH_ARM, 0, -0.046), grip);
      this.add(blade(mr.root - 0.013, mr.radius, mr.chord), this.bladeMaterial, null, grip);

      const ball = this.add(new THREE.SphereGeometry(0.0026, 14, 10), m.steel, null, this.outer);
      const phi = i / this.blades * TAU + Math.PI / 2;
      ball.position.set(Math.sin(phi) * SWASH_OUTER, 0.005, -Math.cos(phi) * SWASH_OUTER);
      const stub = this.add(box(0.006, 0.005, 0.010), m.accent, V(Math.sin(phi) * 0.028, 0.005, -Math.cos(phi) * 0.028), this.outer);
      stub.rotation.y = -phi;
      return { arm, flap, grip, link: new Link(arm, 0.0013, m.steel, m.plastic) };
    });
    // Swash driver: two scissor arms from the hub that take the outer ring along
    this.driverAngle = { 3: Math.PI / 3, 4: Math.PI / 4 }[this.blades] ?? 0;       // clear of the pitch links
    this.drivers = [0, 1].map((i) => {
      const side = new THREE.Group();
      side.rotation.y = -(i * Math.PI + this.driverAngle);
      this.head.add(side);
      return { side, upper: new Link(side, 0.0018, m.anodised, m.anodised), lower: new Link(side, 0.0018, m.anodised, m.anodised) };
    });
    this.disk = new RotorDisk({ ...mr, root: mr.root - 0.013 }, this.blades, this.bladeMaterial.map);
    this.diskTilt = new THREE.Group();
    this.diskTilt.position.copy(this.head.position);
    this.diskTilt.add(this.disk.mesh);
    this.body.add(this.diskTilt);
  }

  // Boom with its struts and the guides of the tail's control rod
  buildBoom() {
    const m = this.m;
    const t = this.frame.tail_rotor;
    const boom = -t.x - 0.050;
    this.add(cylinder(0.014, boom, "z", 28), m.boom, at(-0.075 - boom / 2, 0, t.z));
    for (const x of [-0.105, -0.128]) this.add(ring(0.019, 0.014, 0.012).rotateX(Math.PI / 2), m.anodised, at(x, 0, t.z));
    const name = decal(this.shape.label);
    this.add(label2(m), name, at(0.524 * t.x, 0.0143, t.z));
    this.add(label2(m).rotateY(Math.PI), name, at(0.524 * t.x, -0.0143, t.z));
    if (this.shape.tail_motor) return;
    for (const s of [-1, 1]) {
      const a = at(-0.115, s * 0.028, 0.140);
      const b = at(-0.600, s * 0.013, t.z - 0.012);
      new Link(this.body, 0.0035, m.tubeCarbon, m.aluminium).set(a, b);
    }
    this.add(ring(0.018, 0.014, 0.014).rotateX(Math.PI / 2), m.anodised, at(-0.600, 0, t.z));
    for (const x of [-0.25, -0.40, -0.72, -0.85]) {
      this.add(ring(0.0155, 0.014, 0.008).rotateX(Math.PI / 2), m.plastic, at(x, 0, t.z));
      this.add(ring(0.0035, 0.0018, 0.006, 12).rotateX(Math.PI / 2), m.plastic, at(x, -0.0245 - (x + 0.25) * 0.012, t.z - 0.001 - (x + 0.25) * 0.006));
      this.add(box(0.010, 0.002, 0.006), m.plastic, at(x, -0.0185, t.z));
    }
  }

  buildTail() {
    const m = this.m;
    const t = this.frame.tail_rotor;
    if (!this.shape.fuselage) this.buildBoom();
    if (this.shape.tail_motor) return this.buildTailMotor();
    // Tail case: two plates and the bearings; the output shaft runs across to the left
    const shape = [[0.028, -0.018], [0.030, 0.018], [0.006, 0.024], [-0.018, 0.018], [-0.022, -0.006], [-0.012, -0.024]];
    const side = plate(shape, [[0.018, 0, 0.005]], 0.003, 0.0004).rotateY(Math.PI / 2);
    for (const y of [-0.0165, 0.0165]) this.add(side, m.anodised, at(t.x, y, t.z));
    this.add(cylinder(0.012, 0.030, "x", 28), m.anodised, at(t.x, 0, t.z));
    this.add(cylinder(0.0095, 0.004, "x", 24), m.accent, at(t.x, 0.0185, t.z));
    if (!this.shape.fuselage) this.buildFin();

    // The rotor, turning about the shaft (x); its two blades point up and down
    this.tail = new THREE.Group();
    this.tail.position.copy(at(t.x, 0, t.z));
    this.body.add(this.tail);
    this.add(cylinder(0.003, 0.062, "x", 16), m.steel, V(-0.022, 0, 0), this.tail);
    this.add(box(0.012, 0.022, 0.012), m.anodised, V(t.y, 0, 0), this.tail);
    this.tailBlade = label(128, 256, (c, w, h) => {
      c.fillStyle = "#f3f3ef";
      c.fillRect(0, 0, w, h);
      c.fillStyle = RED;
      c.fillRect(0, 0, w, h * 0.16);
      c.fillRect(0, h * 0.40, w, h * 0.12);
    }, { roughness: 0.35, side: THREE.DoubleSide, transparent: true, forceSinglePass: true });
    this.tailGrips = [0, 1].map((i) => {
      const arm = new THREE.Group();
      arm.position.x = t.y;
      arm.rotation.x = Math.PI / 2 + i * Math.PI;       // -z out along the blade, as on the main rotor
      this.tail.add(arm);
      const grip = new THREE.Group();
      grip.rotation.order = "ZXY";
      arm.add(grip);
      const turned = new THREE.Group();                 // its blade moves edge on: chord across the shaft
      turned.rotation.z = -Math.PI / 2;
      grip.add(turned);
      this.add(cylinder(0.006, 0.020, "z", 20), m.anodised, V(0, 0, -0.018), grip);
      for (const x of [-0.0045, 0.0045]) this.add(box(0.003, 0.012, 0.018), m.anodised, V(x, 0, -0.033), grip);
      this.add(cylinder(0.0015, 0.014, "x", 10), m.steel, V(0, 0, -t.root - 0.004), grip);
      this.add(blade(t.root, t.radius, t.chord), this.tailBlade, null, turned);
      const pin = V(0.002, TAIL_ARM, -0.018);
      this.add(box(0.004, TAIL_ARM, 0.006), m.accent, V(0.001, TAIL_ARM / 2 + 0.002, -0.018), grip);
      return { arm, grip, pin, link: new Link(arm, 0.0010, m.steel, m.plastic) };
    });
    this.slider = new THREE.Group();                    // pitch slider on the shaft
    this.tail.add(this.slider);
    this.add(cylinder(0.0065, 0.008, "x", 20), m.anodised, null, this.slider);
    this.add(box(0.004, 0.040, 0.006), m.accent, V(-0.002, 0, 0), this.slider);
    this.buildTailDisk(t.root);

    // The control rod along the boom and the lever that turns its push into the slider's
    this.lever = new THREE.Group();
    this.lever.position.copy(at(t.x + 0.024, -0.026, t.z + 0.004));
    this.body.add(this.lever);
    this.add(cylinder(0.0028, 0.010, "y", 14), m.aluminium, null, this.lever);
    this.add(box(0.004, 0.004, 0.024), m.accent, V(0, 0, 0.012), this.lever);
    this.add(box(0.016, 0.004, 0.004), m.accent, V(-0.008, 0, 0), this.lever);
    this.add(box(0.012, 0.006, 0.010), m.anodised, at(t.x + 0.024, -0.020, t.z + 0.004));
    this.pushrod = new Link(this.body, 0.0015, m.tubeCarbon, m.aluminium);
    this.pushrod.object.visible = !this.shape.fuselage;       // else it runs inside
  }

  buildFin() {
    const t = this.frame.tail_rotor;
    const fin = plate([[0.030, 0.012], [0.004, 0.100], [-0.020, 0.112], [-0.034, 0.104], [-0.030, 0.0], [-0.040, -0.120],
      [-0.052, -0.158], [-0.030, -0.161], [-0.010, -0.120], [0.014, -0.030]],
    [[-0.016, 0.055, 0.009], [-0.012, 0.028, 0.007], [-0.024, -0.070, 0.008], [-0.032, -0.105, 0.006]], 0.002, 0.0004).rotateY(Math.PI / 2);
    this.add(fin, this.m.carbon, at(t.x, 0.0195, t.z));
  }

  // An outrunner at the end of the boom that turns a fixed propeller: yaw is its speed.
  buildTailMotor() {
    const m = this.m;
    const t = this.frame.tail_rotor;
    this.add(box(0.024, 0.032, 0.046), m.plastic, at(t.x + 0.006, 0, t.z));
    this.add(cylinder(0.024, 0.006, "x", 32), m.anodised, at(t.x, -0.014, t.z));
    if (!this.shape.fuselage) this.buildFin();
    if (!this.shape.fuselage) this.wire([[t.x + 0.030, 0.004, t.z + 0.012], [0.7 * t.x, 0.003, t.z + 0.016], [0.3 * t.x, 0.003, t.z + 0.016], [-0.09, 0.004, t.z + 0.014]], "black", 0.0026);
    this.tail = new THREE.Group();
    this.tail.position.copy(at(t.x, 0, t.z));
    this.body.add(this.tail);
    this.add(cylinder(0.026, 0.020, "x", 36), m.anodised, V(-0.028, 0, 0), this.tail);
    this.add(cylinder(0.0263, 0.004, "x", 36), m.accent, V(-0.028, 0, 0), this.tail);
    this.add(cylinder(0.009, 0.012, "x", 20), m.plastic, V(t.y, 0, 0), this.tail);
    const [skin, tip] = this.shape.propeller_colors ?? ["#f07f13", "#f07f13"];
    this.tailBlade = label(8, 64, (c, w, h) => {
      c.fillStyle = skin;
      c.fillRect(0, 0, w, h);
      c.fillStyle = tip;
      c.fillRect(0, 0, w, h * 0.2);
    }, { roughness: 0.4, side: THREE.DoubleSide, transparent: true, forceSinglePass: true });
    for (const i of [0, 1]) {
      const arm = new THREE.Group();
      arm.position.x = t.y;
      arm.rotation.x = Math.PI / 2 + i * Math.PI;
      this.tail.add(arm);
      const turned = new THREE.Group();
      turned.rotation.z = -Math.PI / 2 - 0.35;
      arm.add(turned);
      this.add(blade(0.004, t.radius, t.chord), this.tailBlade, null, turned);
    }
    this.buildTailDisk(0.004);
  }

  // Turns with the tail, so its blades always stand where they were built.
  buildTailDisk(root) {
    const t = this.frame.tail_rotor;
    this.tailDisk = new RotorDisk({ ...t, root }, 2, this.tailBlade.map);
    this.tailDisk.mesh.rotation.z = -Math.PI / 2;      // it turns the way the tail does
    this.tailDisk.mesh.position.x = t.y;
    this.tail.add(this.tailDisk.mesh);
  }

  buildSkids() {
    const m = this.m;
    const { x: [front, rear], y } = this.frame.skids;
    for (const s of [-1, 1]) {
      this.add(tube([at(front + 0.050, s * y, 0.024), at(front + 0.030, s * y, 0.010), at(front, s * y, 0.005), at(0, s * y, 0.005), at(rear - 0.035, s * y, 0.005)],
        0.005, 60, 14), m.skid);
      this.add(new THREE.SphereGeometry(0.0056, 14, 10), m.black, at(front + 0.050, s * y, 0.024));
      this.add(cylinder(0.0056, 0.008, "z", 14), m.black, at(rear - 0.036, s * y, 0.005));
    }
    for (const x of [front - 0.030, rear + 0.055]) {
      this.add(tube([at(x, -y, 0.006), at(x, -y * 0.86, 0.036), at(x, -0.050, 0.068), at(x, -0.026, 0.0735), at(x, 0.026, 0.0735), at(x, 0.050, 0.068),
        at(x, y * 0.86, 0.036), at(x, y, 0.006)], 0.0052, 80, 12), m.plastic);
      this.add(box(0.060, 0.006, 0.020), m.plastic, at(x, 0, 0.0745));
      for (const s of [-1, 1]) this.add(cylinder(0.0075, 0.018, "z", 16), m.plastic, at(x, s * y, 0.006));
    }
  }

  buildCanopy() {
    // Half width, bottom and top along x, nose first; smooth in between.
    const stations = [[0.425, 0.003, 0.150, 0.155], [0.418, 0.020, 0.134, 0.170], [0.395, 0.041, 0.112, 0.192], [0.350, 0.058, 0.094, 0.219],
      [0.290, 0.068, 0.080, 0.246], [0.220, 0.073, 0.072, 0.270], [0.150, 0.077, 0.070, 0.286], [0.080, 0.078, 0.074, 0.292],
      [0.020, 0.0775, 0.084, 0.284], [-0.060, 0.072, 0.104, 0.262]];
    const curve = (k) => (x) => {
      let i = stations.findIndex((s) => s[0] <= x);
      if (i < 0) i = stations.length - 1;
      if (i === 0) return stations[0][k];
      const [p, q] = [stations[i - 1], stations[i]];
      const o = stations[Math.max(0, i - 2)];
      const n = stations[Math.min(stations.length - 1, i + 1)];
      const h = p[0] - q[0];
      const t = (p[0] - x) / h;
      const m0 = (q[k] - o[k]) / ((o[0] - q[0]) || h) * h;
      const m1 = (n[k] - p[k]) / ((p[0] - n[0]) || h) * h;
      return (2 * t ** 3 - 3 * t ** 2 + 1) * p[k] + (t ** 3 - 2 * t ** 2 + t) * m0 + (3 * t ** 2 - 2 * t ** 3) * q[k] + (t ** 3 - t ** 2) * m1;
    };
    const [width, bottom, top] = [curve(1), curve(2), curve(3)];
    const around = 72;
    const rows = Array.from({ length: 49 }, (_, r) => Array.from({ length: around + 1 }, (_, i) => {
      const a = i / around * TAU;                      // 0 = belly, a quarter round = right side
      const up = (1 - Math.cos(a)) / 2;                // 0 belly .. 1 spine
      const back = -0.050 + 0.100 * Math.max(0, up - 0.62) / 0.38 + 0.03 * Math.max(0, 0.3 - up) / 0.3;   // cut out around the shaft
      const s = (r / 48) ** 1.5;                       // finer at the nose
      const x = 0.425 - s * (0.425 - back);
      const round = (v) => Math.sign(v) * Math.abs(v) ** 0.82;
      const [b, t] = [bottom(x), top(x)];
      return at(x, round(Math.sin(a)) * width(x), (b + t) / 2 - round(Math.cos(a)) * (t - b) / 2);
    }));
    // The two sides in different colours and a dark belly: from far away that is how an RC
    // pilot sees which way the heli points and leans.
    const [main, right, left] = this.shape.colors;
    const paint = canvasTexture(2048, 1024, (c, w, h) => {        // canvas top = the open rear end
      c.fillStyle = main;
      c.fillRect(0, 0, w, h);
      for (const [flip, color] of [[0, right], [1, left]]) {
        c.save();
        if (flip) { c.translate(w, 0); c.scale(-1, 1); }
        c.fillStyle = color;
        c.beginPath();
        c.moveTo(0, h * 0.86); c.bezierCurveTo(w * 0.16, h * 0.74, w * 0.20, h * 0.40, w * 0.36, 0);
        c.lineTo(0, 0);
        c.fill();
        c.strokeStyle = "#ffffff";
        c.lineWidth = 12;
        c.beginPath();
        c.moveTo(0, h * 0.90); c.bezierCurveTo(w * 0.18, h * 0.76, w * 0.22, h * 0.42, w * 0.38, 0);
        c.stroke();
        c.fillStyle = BLACK;
        c.fillRect(0, 0, w * 0.085, h);
        c.beginPath();                                            // side window and windscreen
        c.moveTo(w * 0.5, h * 0.66); c.bezierCurveTo(w * 0.40, h * 0.66, w * 0.355, h * 0.56, w * 0.36, h * 0.46);
        c.bezierCurveTo(w * 0.37, h * 0.36, w * 0.43, h * 0.33, w * 0.5, h * 0.33);
        c.fill();
        c.restore();
      }
      const glass = c.createLinearGradient(0, h * 0.33, 0, h * 0.66);
      glass.addColorStop(0, "rgba(150,190,225,.0)");
      glass.addColorStop(1, "rgba(150,190,225,.40)");
      c.fillStyle = glass;
      c.beginPath();
      c.ellipse(w * 0.5, h * 0.50, w * 0.105, h * 0.13, 0, 0, TAU);
      c.fill();
      for (const [u, turn] of [[0.215, -1], [0.785, 1]]) {        // the name along both sides
        c.save();
        c.translate(w * u, h * 0.22);
        c.rotate(-turn * Math.PI / 2);
        c.scale(0.5, 1.5);
        drawWordmark(c, wordmark.white, 0, 0, 640);
        c.restore();
      }
    });
    this.canopy = this.add(loft(rows), new THREE.MeshPhysicalMaterial({
      map: paint, roughness: 0.3, clearcoat: 1, clearcoatRoughness: 0.06, side: THREE.DoubleSide,
    }));
    for (const s of [-1, 1]) {                                    // grommets on their posts
      this.add(cylinder(0.0055, 0.004, "x", 20), this.m.black, at(-0.030, s * (width(-0.030) - 0.0005), 0.183), this.canopy);
      const post = width(-0.030) - this.wide;
      this.add(cylinder(0.0022, post, "x", 12), this.m.aluminium, at(-0.030, s * (this.wide + post / 2), 0.183));
    }
  }

  // The model's body axes are forward, right, down; q turns them into along, right, down.
  // Here (x, y, z) = (right, up, -along), so the vector part maps the same way.
  static orientation([w, x, y, z], target) {
    return target.set(y, -z, -x, w);
  }

  update(state, dt) {
    const [along, right, up] = state.pos;
    this.object.position.set(right, up, -along);
    FblHeli.orientation(state.qFrom ?? state.q, this.object.quaternion);
    if (state.qFrom) this.object.quaternion.slerp(FblHeli.orientation(state.qTo, this.next), state.mix);
    // The model's landing gear is a soft spring that a rotor pushing down presses in by
    // centimetres. The real one hardly gives: the skids stay on the ground.
    const lowest = Math.min(...this.skidPoints.map((p) => this.corner.copy(p).applyQuaternion(this.object.quaternion).y));
    this.object.position.y = Math.max(up, -lowest);
    this.turn(state, dt);
    this.controls(state);
    this.led.visible = state.fc === "ok" && (state.armed || performance.now() % 1000 < 500);
  }

  // Past a few hundred rpm the eye sees a disk (rotor.js). What turns is kept below the speed at
  // which it would seem to stand or run backwards on a 60 Hz screen.
  turn({ rpm, crash, tail, coning }, dt) {
    const step = (speed, limit) => Math.min(speed, limit) / 60 * TAU * dt;
    const t = this.frame.tail_rotor;
    const tailRpm = this.config.tailMotor ? 9000 * Math.sqrt(Math.max(0, tail)) : rpm * t.ratio;
    this.angle += step(rpm, 420);
    this.motorAngle += step(rpm * this.frame.drive.gear_ratio, 330);
    this.tailAngle += step(tailRpm, 420);
    this.head.rotation.y = this.shaft.rotation.y = this.outer.rotation.y = -this.angle;
    this.bell.rotation.y = this.shape.direct_drive ? -this.angle : this.motorAngle;
    if (this.tubeGear) this.tubeGear.rotation.z = this.motorAngle;
    this.tail.rotation.x = -this.tailAngle;            // leading edges first: the upper blade moves forward

    const fade = (materials, parts, opacity) => {
      for (const material of materials) material.opacity = opacity;
      for (const o of parts) {
        o.visible = opacity > 0;
        o.castShadow = opacity > 0.5;
      }
    };
    const fadeHub = (hub, opacity) => {
      if (!hub) return;
      fade(hub.materials, hub.parts, opacity);
      hub.blur.material.opacity = 1 - opacity;
      hub.blur.visible = opacity < 1 && !crash;
    };
    const main = this.disk.update(rpm, this.angle, coning);
    fade([this.bladeMaterial], this.mainBlades, main);
    fadeHub(this.hub, main);
    const back = this.tailDisk.update(tailRpm, Math.PI / 2);
    fade([this.tailBlade], this.tailBlades, back);
    fadeHub(this.tailHub, back);
    for (const { grip } of this.arms) grip.visible = !crash;
    if (crash) this.disk.mesh.visible = this.disk.shadow.visible = false;
  }

  // From the mixer's collective, cyclic and yaw to every link.
  controls({ coll, cyc: [roll, pitch], tail, disc: [b1s, a1s], coning }) {
    const mr = this.frame.main_rotor;
    const rad = (deg) => deg * Math.PI / 180;
    const th0 = rad(mr.collective_deg) * coll;
    const thS = rad(mr.cyclic_deg) * pitch;             // blade pitch th0 + thS sin(psi) + thC cos(psi)
    const thC = -rad(mr.cyclic_deg) * roll;

    // Swashplate: its height over the azimuth phi is what the grip a quarter turn behind needs
    const height = (phi) => PITCH_ARM * (th0 - thS * Math.cos(phi) + thC * Math.sin(phi));
    const slopeX = PITCH_ARM * thC / SWASH_OUTER;        // up towards the right
    const slopeZ = PITCH_ARM * thS / SWASH_OUTER;        // up towards the tail
    this.swash.position.copy(at(0, 0, SWASH_Z + PITCH_ARM * th0));
    this.swash.quaternion.setFromUnitVectors(Link.up, V(-slopeX, 1, -slopeZ).normalize());
    this.swash.updateMatrix();

    // Servo horns: as far as their ball on the plate goes up or down
    for (const { phi, direction, horn, link } of this.cyclic) {
      const ball = V(Math.sin(phi) * SWASH_INNER, -0.004, -Math.cos(phi) * SWASH_INNER).applyMatrix4(this.swash.matrix);
      const lift = Math.max(-0.95, Math.min(0.95, (ball.y - (SWASH_Z - 0.004)) / HORN));
      const angle = Math.asin(lift);
      horn.rotation.x = direction * angle;
      const servo = horn.parent.position;
      link.set(V(servo.x + horn.position.x, servo.y + HORN * lift, servo.z - direction * HORN * Math.cos(angle)), ball);
    }

    // Blades: pitch and flapping at their own azimuth, the links from the turning plate
    const below = SWASH_Z + 0.005 - mr.hub_z;
    this.arms.forEach(({ flap, grip, link }, i) => {
      const psi = this.angle + i / this.blades * TAU;
      const pitchNow = th0 + thS * Math.sin(psi) + thC * Math.cos(psi);
      flap.rotation.x = coning + a1s * Math.cos(psi) - b1s * Math.sin(psi);
      grip.rotation.z = pitchNow;
      link.set(V(SWASH_OUTER, below + height(psi + Math.PI / 2), 0),
        V(PITCH_ARM * Math.cos(pitchNow), PITCH_ARM * Math.sin(pitchNow), -0.046));
    });
    this.drivers.forEach(({ upper, lower }, i) => {
      const psi = this.angle + i * Math.PI + this.driverAngle;
      const foot = V(0, below + height(psi), -0.0265);
      const top = V(0, -0.026, -0.011);
      const knee = V(0, (foot.y + top.y) / 2 + 0.001, -0.040 - 0.3 * (foot.y - below));
      upper.set(top, knee);
      lower.set(knee, foot);
    });
    this.diskTilt.rotation.set(a1s, 0, -b1s);

    if (this.shape.tail_motor) return;
    // Tail: servo, rod, lever, slider, grips. More pitch pushes the tail to the left.
    const t = this.frame.tail_rotor;
    const tailPitch = -rad(t.pitch_deg) * tail;
    const slide = TAIL_ARM * Math.sin(tailPitch);
    this.slider.position.x = t.y + 0.017 + slide;
    for (const { grip, pin, link } of this.tailGrips) {
      grip.rotation.z = tailPitch;
      link.set(V(0.015 + slide, TAIL_ARM * 0.95, 0), pin.clone().applyEuler(grip.rotation));
    }
    const lever = Math.asin(Math.max(-0.9, Math.min(0.9, slide / 0.022)));
    this.lever.rotation.y = lever;
    this.tailServo.rotation.x = -Math.asin(Math.max(-0.9, Math.min(0.9, slide / HORN)));
    const servo = this.tailServo.parent.position;
    const hornTip = V(servo.x + this.tailServo.position.x, servo.y + HORN * Math.cos(this.tailServo.rotation.x),
      servo.z + HORN * Math.sin(this.tailServo.rotation.x));
    const leverTip = V(-0.016, 0, 0).applyEuler(this.lever.rotation).add(this.lever.position);
    this.pushrod.set(hornTip, leverTip);
  }
}

const label2 = () => new THREE.CylinderGeometry(0.01435, 0.01435, 0.30, 20, 1, true, -0.75, 1.5)
  .rotateX(-Math.PI / 2).rotateZ(-Math.PI / 2).translate(-0.0143, 0, 0);

function decal(size) {
  return label(128, 1024, (c, h, w) => {           // its width goes round the boom, its height along it
    c.clearRect(0, 0, h, w);
    c.translate(h / 2, w / 2);
    c.rotate(-Math.PI / 2);
    c.translate(-w / 2, -h / 2);
    text(c, `ROTORFLIGHT  ${size}`, w / 2, h / 2, 74, "#15161a");
  }, { transparent: true, polygonOffset: true, polygonOffsetFactor: -2 });
}
