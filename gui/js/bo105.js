// The fuselage of a scale helicopter in the shape of a Bo 105, around the mechanics of fbl.js:
// the glazed cabin with its engine cowling (comes off like a canopy), the boom, the swept fin
// with the tail rotor on top, the stabilizer with its end plates and the high skids.
//
// Lengths at 1:6.15 (rotor radius 0.8 m), in the airframe's axes: x forward of the main shaft,
// y right, z up from the ground. Shapes are given as seen from the side, (x, z).
import * as THREE from "three";
import { drawWordmark, wordmark } from "./brand.js";
import { V, box, canvasTexture, cylinder, loft, plate, tube } from "./shapes.js";

const TAU = 2 * Math.PI;
const GLASS = "#1b2a38";
const POD = { corner: 0.72, rows: [      // half width, bottom and top along x, nose first
  [0.402, 0.003, 0.196, 0.204], [0.396, 0.040, 0.158, 0.236], [0.375, 0.078, 0.130, 0.266], [0.335, 0.106, 0.108, 0.296],
  [0.280, 0.122, 0.095, 0.325], [0.215, 0.128, 0.090, 0.346], [0.140, 0.129, 0.088, 0.352], [0.000, 0.129, 0.088, 0.352],
  [-0.100, 0.128, 0.092, 0.352], [-0.180, 0.118, 0.122, 0.351], [-0.240, 0.094, 0.182, 0.350], [-0.285, 0.060, 0.246, 0.349], [-0.315, 0.0365, 0.2755, 0.3485]] };
const COWLING = { corner: 0.80, rows: [
  [0.170, 0.030, 0.330, 0.351], [0.150, 0.056, 0.330, 0.368], [0.090, 0.074, 0.330, 0.394], [0.020, 0.079, 0.330, 0.402],
  [-0.080, 0.077, 0.330, 0.401], [-0.180, 0.064, 0.325, 0.389], [-0.260, 0.042, 0.320, 0.366], [-0.310, 0.022, 0.318, 0.350]] };
const BOOM = { corner: 1, rows: [[-0.300, 0.036, 0.276, 0.348], [-0.600, 0.031, 0.281, 0.343], [-0.900, 0.024, 0.288, 0.336], [-0.930, 0.012, 0.300, 0.330]] };

// Smooth through the rows' column k.
function curve(rows, k) {
  const slope = (i) => {
    const [a, b] = [rows[Math.max(0, i - 1)], rows[Math.min(rows.length - 1, i + 1)]];
    return (b[k] - a[k]) / (b[0] - a[0]);
  };
  return (x) => {
    const behind = rows.findIndex((r) => r[0] <= x);
    const i = behind < 0 ? rows.length - 1 : Math.max(1, behind);
    const [p, q] = [rows[i - 1], rows[i]];
    const h = q[0] - p[0];
    const t = Math.min(1, Math.max(0, (x - p[0]) / h));
    return (2 * t ** 3 - 3 * t ** 2 + 1) * p[k] + (t ** 3 - 2 * t ** 2 + t) * h * slope(i - 1)
      + (3 * t ** 2 - 2 * t ** 3) * q[k] + (t ** 3 - t ** 2) * h * slope(i);
  };
}

// A skin over rows of rounded sections, and the way back from the side view to its texture.
class Skin {
  constructor({ corner, rows }) {
    this.corner = corner;
    this.front = rows[0][0];
    this.length = rows[0][0] - rows.at(-1)[0];
    [this.width, this.bottom, this.top] = [1, 2, 3].map((k) => curve(rows, k));
  }

  geometry(at, lengthwise = 64, around = 72) {
    const round = (v) => Math.sign(v) * Math.abs(v) ** this.corner;
    return loft(Array.from({ length: lengthwise + 1 }, (_, r) => {
      const x = this.front - (r / lengthwise) ** 1.4 * this.length;          // finer at the nose
      const [b, t] = [this.bottom(x), this.top(x)];
      return Array.from({ length: around + 1 }, (_, i) => {
        const a = i / around * TAU;                    // 0 = belly, a quarter round = right side
        return at(x, round(Math.sin(a)) * this.width(x), (b + t) / 2 - round(Math.cos(a)) * (t - b) / 2);
      });
    }));
  }

  // Where (x, z) on the right side is on the texture, 0..1 from its left and top edge.
  spot(x, z) {
    const [b, t] = [this.bottom(x), this.top(x)];
    const q = Math.max(-1, Math.min(1, (2 * z - b - t) / (t - b)));
    const u = Math.acos(-Math.sign(q) * Math.abs(q) ** (1 / this.corner)) / TAU;
    const v = (Math.max(0, Math.min(this.length, this.front - x)) / this.length) ** (1 / 1.4);
    return [u, 1 - v];
  }

  // A shape drawn from its corners in the side view, on the right side (side 1) or the left (-1).
  outline(c, w, h, points, side) {
    c.beginPath();
    points.forEach(([x, z], i) => {
      const [x1, z1] = points[(i + 1) % points.length];
      for (let k = 0; k < 12; k++) {
        const [u, v] = this.spot(x + (x1 - x) * k / 12, z + (z1 - z) * k / 12);
        const px = (side > 0 ? u : 1 - u) * w;
        if (i + k) c.lineTo(px, v * h);
        else c.moveTo(px, v * h);
      }
    });
    c.closePath();
  }
}

const painted = (map, more = {}) => new THREE.MeshPhysicalMaterial({
  map, roughness: 0.3, clearcoat: 1, clearcoatRoughness: 0.06, side: THREE.DoubleSide, ...more,
});

function lettering(c, string, x, y, turn, size, color, stretch = 1) {
  c.save();
  c.translate(x, y);
  c.rotate(turn * Math.PI / 2);
  c.scale(stretch, 1);
  c.fillStyle = color;
  c.font = `bold ${size}px "Segoe UI", sans-serif`;
  c.textAlign = "center";
  c.textBaseline = "middle";
  c.fillText(string, 0, 0);
  c.restore();
}

const WINDOWS = [
  [[0.262, 0.222], [0.150, 0.218], [0.150, 0.318], [0.222, 0.318]],          // front door
  [[0.132, 0.218], [0.020, 0.218], [0.020, 0.318], [0.132, 0.318]],          // sliding door
  [[0.002, 0.222], [-0.085, 0.230], [-0.075, 0.314], [0.002, 0.316]],
  [[0.352, 0.118], [0.292, 0.108], [0.286, 0.150], [0.345, 0.160]],          // for the pilot's feet
];
const WINDSCREEN = [[0.402, 0.205], [0.345, 0.196], [0.285, 0.205], [0.240, 0.318], [0.235, 0.360], [0.300, 0.360], [0.350, 0.360], [0.390, 0.360], [0.402, 0.300]];
const STRIPE = [[0.402, 0.190], [0.340, 0.186], [0.260, 0.205], [-0.080, 0.205], [-0.190, 0.262], [-0.315, 0.318],
  [-0.315, 0.285], [-0.240, 0.235], [-0.130, 0.158], [0.000, 0.142], [0.260, 0.142], [0.350, 0.164], [0.402, 0.184]];

function podPaint(skin, [main, right, left]) {
  return canvasTexture(2048, 2048, (c, w, h) => {              // canvas top = the rear end
    c.fillStyle = main;
    c.fillRect(0, 0, w, h);
    c.lineJoin = "round";
    for (const [side, color] of [[1, right], [-1, left]]) {
      c.fillStyle = "#2a2d33";                                 // dark belly
      skin.outline(c, w, h, [[0.402, 0.05], [0.402, 0.150], [0.300, 0.112], [-0.100, 0.112], [-0.315, 0.275], [-0.315, 0.05]], side);
      c.fill();
      c.fillStyle = color;
      skin.outline(c, w, h, STRIPE, side);
      c.fill();
      c.strokeStyle = "rgba(20,24,30,.45)";                    // doors
      c.lineWidth = 3;
      for (const door of [[[0.272, 0.120], [0.141, 0.114], [0.141, 0.330], [0.215, 0.330]], [[0.141, 0.114], [0.011, 0.114], [0.011, 0.330], [0.141, 0.330]]]) {
        skin.outline(c, w, h, door, side);
        c.stroke();
      }
      c.fillStyle = GLASS;
      c.strokeStyle = "#0c1218";
      c.lineWidth = 9;
      for (const window of [...WINDOWS, WINDSCREEN]) {
        skin.outline(c, w, h, window, side);
        c.stroke();
        c.fill();
      }
      c.fillStyle = "rgba(170,205,235,.22)";                   // the sky in the glass
      for (const [[x0, z0], [x1], , [x3, z3]] of WINDOWS.slice(0, 3)) {
        skin.outline(c, w, h, [[x3, z3], [x3 - 0.4 * (x3 - x1), z3], [x0 - 0.75 * (x0 - x1), z0], [x0 - 0.35 * (x0 - x1), z0]], side);
        c.fill();
      }
    }
    c.fillStyle = main;                                        // post between the windscreens
    const [, top] = skin.spot(0.235, 0.36);
    c.fillRect(w * 0.4965, top * h, w * 0.007, h);
    for (const [u, turn] of [[skin.spot(0.02, 0.173)[0], 1], [1 - skin.spot(0.02, 0.173)[0], -1]]) {
      c.save();
      c.translate(u * w, skin.spot(0.075, 0.173)[1] * h);
      c.rotate(turn * Math.PI / 2);
      c.scale(1.35, 1);
      drawWordmark(c, wordmark.white, 0, 0, 470);
      c.restore();
    }
  });
}

function boomPaint(skin, [main, right, left]) {
  return canvasTexture(1024, 2048, (c, w, h) => {
    c.fillStyle = main;
    c.fillRect(0, 0, w, h);
    for (const [side, color] of [[1, right], [-1, left]]) {
      c.fillStyle = color;
      skin.outline(c, w, h, [[-0.300, 0.322], [-0.930, 0.316], [-0.930, 0.302], [-0.300, 0.286]], side);
      c.fill();
    }
  });
}

// Adds the fuselage to heli.body. `at` places a point of the airframe. Returns what comes off.
export function buildBo105(heli, at) {
  const { m, shape, frame } = heli;
  const { colors } = shape;
  const add = (...args) => heli.add(...args);

  // Cabin and cowling
  const shell = new THREE.Group();
  heli.body.add(shell);
  const pod = new Skin(POD);
  add(pod.geometry(at), painted(podPaint(pod, colors)), null, shell);
  const cowling = new Skin(COWLING);
  add(cowling.geometry(at, 40, 48), painted(canvasTexture(1024, 1024, (c, w, h) => {
    c.fillStyle = colors[0];
    c.fillRect(0, 0, w, h);
    for (const side of [1, -1]) {
      c.fillStyle = "#23262c";                                 // air intakes and vents
      for (const x of [0.105, 0.040, -0.110, -0.140]) {
        cowling.outline(c, w, h, [[x, 0.362], [x - 0.020, 0.362], [x - 0.020, 0.380], [x, 0.380]], side);
        c.fill();
      }
    }
    // open around the mast
    c.fillStyle = "#17191d";
    c.beginPath();
    c.ellipse(w / 2, cowling.spot(0.0, 0.41)[1] * h, w * 0.085, h * 0.075, 0, 0, TAU);
    c.fill();
  })), null, shell);
  for (const s of [-1, 1]) {
    const pipe = add(cylinder(0.0125, 0.055, "z", 20), m.steel, at(-0.190, s * 0.062, 0.372), shell);      // exhausts
    pipe.rotation.y = s * 0.5;
    add(cylinder(0.0105, 0.002, "z", 20), m.black, V(0, 0, 0.028), pipe);
    add(tube([at(0.225, s * 0.131, 0.215), at(0.225, s * 0.137, 0.212), at(0.205, s * 0.137, 0.212)], 0.0016, 10, 6), m.plastic, null, shell);
    add(box(0.003, 0.004, 0.022), m.plastic, at(0.120, s * 0.1305, 0.200), shell);
  }
  add(new THREE.SphereGeometry(0.012, 20, 14), m.white, at(0.325, 0, 0.106), shell);                       // landing light
  for (const s of [-1, 1]) {                                                                                // wipers
    add(tube([at(0.395, s * 0.012, 0.218), at(0.372, s * 0.030, 0.256)], 0.0012, 6, 6), m.black, null, shell);
  }

  // Boom with the drive tube in it, its cover on top
  const boom = new Skin(BOOM);
  add(boom.geometry(at, 24, 40), painted(boomPaint(boom, colors)));
  add(cylinder(0.014, 0.300, "z", 20), m.tubeCarbon, at(-0.225, 0, 0.312));
  const white = painted(null, { color: colors[0] });
  add(box(0.014, 0.010, 0.560), white, at(-0.600, 0, 0.346));

  // Swept fin with the tail rotor's gearbox at its top, bumper below
  const across = (outline, holes, thick) => plate(outline, holes, thick, 0.0012).rotateY(Math.PI / 2);      // (x, z) upright along the heli
  const t = frame.tail_rotor;
  const fin = [[-0.845, 0.334], [-0.900, 0.392], [-0.948, 0.508], [-0.962, 0.520], [-1.000, 0.520], [-1.004, 0.505], [-0.972, 0.330], [-0.940, 0.286], [-0.880, 0.290]];
  const upright = (outline) => outline.map(([x, z]) => [x, z - 0.4]);
  add(across(upright(fin), [], 0.012), white, at(0, 0, 0.4));
  add(across(upright([[-0.940, 0.486], [-0.948, 0.508], [-0.962, 0.520], [-1.000, 0.520], [-1.004, 0.505], [-1.000, 0.486]]), [], 0.0128),
    painted(null, { color: colors[1] }), at(0, 0, 0.4));
  add(tube([at(-0.895, 0, 0.292), at(-0.925, 0, 0.250), at(-0.965, 0, 0.236)], 0.0035, 20, 8), m.plastic);
  add(cylinder(0.018, 0.026, "x", 28), m.anodised, at(t.x, 0, t.z + frame.lift));

  // Stabilizer, its end plates outwards of it
  add(plate([[-0.735, 0.196], [-0.735, -0.196], [-0.820, -0.196], [-0.820, 0.196]], [], 0.009, 0.001).rotateX(-Math.PI / 2).rotateY(Math.PI / 2), white, at(0, 0, 0.330));
  for (const s of [-1, 1]) {
    const color = painted(null, { color: colors[s > 0 ? 1 : 2] });
    add(across(upright([[-0.735, 0.330], [-0.775, 0.402], [-0.840, 0.402], [-0.826, 0.330], [-0.846, 0.262], [-0.790, 0.262]]), [], 0.006), color, at(0, s * 0.199, 0.4));
    add(new THREE.SphereGeometry(0.0042, 12, 8), new THREE.MeshBasicMaterial({ color: s > 0 ? "#19d35a" : "#ff2a2a" }), at(-0.738, s * 0.199, 0.332));
  }

  // The status light as the anti-collision beacon
  add(cylinder(0.007, 0.006, "y", 16), m.plastic, at(-0.982, 0, 0.523));
  heli.led = add(new THREE.SphereGeometry(0.0072, 14, 10), new THREE.MeshBasicMaterial({ color: "#ff3020" }), at(-0.982, 0, 0.530));

  // High skids on two bows
  const [front, rear, y] = [...frame.skids.x, frame.skids.y];
  for (const s of [-1, 1]) {
    add(tube([at(front + 0.070, s * y, 0.045), at(front + 0.050, s * y, 0.018), at(front, s * y, 0.0065), at(0, s * y, 0.0065), at(rear - 0.060, s * y, 0.0065)], 0.0065, 60, 14), m.skid);
    add(new THREE.SphereGeometry(0.0068, 14, 10), m.skid, at(front + 0.070, s * y, 0.045));
  }
  for (const x of [front - 0.055, rear + 0.045]) {
    add(tube([at(x, -y, 0.008), at(x, -y * 0.90, 0.045), at(x, -0.120, 0.088), at(x, -0.050, 0.099), at(x, 0.050, 0.099), at(x, 0.120, 0.088),
      at(x, y * 0.90, 0.045), at(x, y, 0.008)], 0.0062, 80, 12), m.skid);
  }
  return shell;
}
