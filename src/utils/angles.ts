export const HALF_TURN_DEG = 180
export const HALF_TURN_RAD = Math.PI

/** Return the signed equivalent in the inclusive range [-180°, 180°]. */
export function signedAngleDegrees(value: number) {
  if (!Number.isFinite(value)) return 0
  const wrapped = ((value + HALF_TURN_DEG) % 360 + 360) % 360 - HALF_TURN_DEG
  return wrapped === -HALF_TURN_DEG ? HALF_TURN_DEG : wrapped
}

export function clampPendulumRadians(value: number) {
  if (!Number.isFinite(value)) return 0
  return Math.max(-HALF_TURN_RAD, Math.min(HALF_TURN_RAD, value))
}

export function signedAngleRadians(value: number) {
  return signedAngleDegrees(value * 180 / Math.PI) * Math.PI / 180
}
