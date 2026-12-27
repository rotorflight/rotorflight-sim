// How far to zoom in on an aircraft at `distance` metres: a horizontal field of
// view in degrees.
//
// Up close it is the normal 55 deg view. Further out the view narrows, but more
// slowly than the aircraft shrinks, so it still gets smaller with distance - an
// RC pilot needs that cue.

export const NORMAL_FOV_DEG = 55;
const NEAR_SPANS = 9;          // rotor diameters: 14 m for a 700, 4 m for a 200
const EXPONENT = 0.7;
const MIN_FOV_DEG = 12;

export function autoZoomFov(distance, span) {
  const near = NEAR_SPANS * span;
  if (distance <= near) return NORMAL_FOV_DEG;
  return Math.max(MIN_FOV_DEG, NORMAL_FOV_DEG * (near / distance) ** EXPONENT);
}
