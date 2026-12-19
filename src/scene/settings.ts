import type { TelemetrySample } from '../types/simulation'

export const cameras = {
  Perspective: [-26, 13],
  Front: [0, 0],
  Side: [-90, 2],
  Rear: [180, 6],
  Top: [-20, 85],
} as const
export type CameraName = keyof typeof cameras
export const defaultLayers = {
  labels: true, grid: true, hardware: true, vectors: false, gauges: false, trail: false,
}
export type Layers = typeof defaultLayers
export interface Frame {
  playing?: boolean
  theta: number
  phi: number
  sample: TelemetrySample | null
  limit: number
  energyScale: number
}

