import type { ControlParameters, ParamsResponse, StatusResponse, TelemetrySample } from '../types/simulation'
import { decodeTelemetry } from './telemetry'

type Args = Record<string, unknown>
type Listener = (payload: unknown) => void
const subscriptions = new Map<string, Set<Listener>>()

function emit(event: string, value: unknown) {
  subscriptions.get(event)?.forEach(listener => listener(value))
}

export function subscribe<T>(event: string, listener: (event: { payload: T }) => void) {
  const cb = (payload: unknown) => listener({ payload: payload as T })
  const group = subscriptions.get(event) ?? new Set()
  subscriptions.set(event, group)
  group.add(cb)
  return Promise.resolve(() => { group.delete(cb) })
}

class Solver {
  private worker = new Worker(new URL('./solver.worker.ts', import.meta.url), { type: 'module' })
  private sequence = 0
  private pending = new Map<number, { resolve: Listener; reject: Listener }>()

  constructor() {
    this.worker.onmessage = ({ data }) => {
      if (data.event === 'live-telemetry') return emit('telemetry-batch', decodeTelemetry(data.value, data.mode))
      if (data.event) return emit(data.event, data.value)
      const pending = this.pending.get(data.id)
      this.pending.delete(data.id)
      if (data.error) pending?.reject(data.error)
      else pending?.resolve(data.result)
    }
    this.worker.onerror = e => this.close(e.message)
  }

  request<T>(name: string, args: Args = {}) {
    return new Promise<T>((resolve, reject) => {
      const id = this.sequence++
      this.pending.set(id, { resolve: resolve as Listener, reject })
      this.worker.postMessage({ name, args, id })
    })
  }

  close(reason = 'Cancelled') {
    this.worker.terminate()
    this.pending.forEach(x => x.reject(reason))
    this.pending.clear()
  }
}

export function previewRun(params: ParamsResponse, status: StatusResponse, seconds: number) {
  const solver = new Solver()
  const result = solver.request<TelemetrySample[]>('preview', { params, status, seconds })
    .finally(() => solver.close())
  return { result, cancel: () => solver.close() }
}

let ready: Promise<Solver> | undefined
let tuner: Solver | undefined
const key = 'rwip_browser_settings_v1'

function readStored(): Args {
  try {
    return JSON.parse(localStorage.getItem(key) || '{}')
  } catch { return {} }
}

async function start() {
  const lab = new Solver()
  await lab.request('initialize', readStored())
  return lab
}

export async function browserInvoke<T>(name: string, args: Args = {}): Promise<T> {
  const lab = await (ready ??= start())
  if (name === 'stop_auto_tuner') {
    tuner?.close()
    tuner = undefined
    return undefined as T
  }
  if (name === 'compute_roa_map_cmd' || name === 'start_auto_tuner') {
    const params = await lab.request<ParamsResponse>('get_params')
    const job = new Solver()
    try {
      if (name === 'compute_roa_map_cmd') return await job.request(name, { params, ...args })
      tuner?.close()
      tuner = job
      const control = await job.request<ControlParameters>(name, { params, ...args })
      if (job === tuner) await browserInvoke('update_params', { request: { control } })
    } catch (err) {
      if (err !== 'Cancelled') throw err
    } finally {
      if (tuner === job) tuner = undefined
      job.close()
    }
    return undefined as T
  }
  if (name === 'reload_settings') {
    const params = await lab.request<T>('initialize', readStored())
    emit('params-update', params)
    emit('telemetry-batch', [await lab.request('sample')])
    return params
  }
  const value = await lab.request<T>(name, args)
  if (['set_speed', 'set_control_mode', 'update_params', 'update_observer_config'].includes(name)) {
    const [params, status] = await Promise.all([lab.request('get_params'), lab.request<StatusResponse>('get_status')])
    try {
      localStorage.setItem(key, JSON.stringify({ params, status: { ...status, active_disturbances: [] } }))
    } catch { /* Storage is optional for browser sessions. */ }
  }
  return value
}
