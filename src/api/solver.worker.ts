import { printedGeometry } from '../model/geometry'
import init, { Engine } from './generated/rwip_web'
import type { ParamsResponse, StatusResponse, TelemetrySample } from '../types/simulation'

const ready = init()
function send(event: string, value: unknown) {
  self.postMessage({ event, value })
}

let engine: Engine
let params: ParamsResponse
let status: StatusResponse
let tick: number | undefined
let previous = 0

function command<T>(name: string, args: unknown = {}): T {
  return JSON.parse(engine.command(name, JSON.stringify(args)))
}

function updateStatus() {
  const running = status?.status === 'running'
  status = command('get_status')
  send('status-update', status)
  if (status.status === 'running' && !running) {
    previous = performance.now()
    tick = self.setInterval(advance, 16)
  } else if (status.status !== 'running' && running) {
    clearInterval(tick)
  }
}

function advance() {
  const now = performance.now()
  const value = engine.advance_live((now - previous) / 1000)
  previous = now
  if (!value.length) return
  self.postMessage({ event: 'live-telemetry', value, mode: status.control_mode }, { transfer: [value.buffer] })
  if (status.active_disturbances.length !== engine.disturbance_count()) updateStatus()
}

function configure(request: ParamsResponse, setup?: StatusResponse) {
  params = command('update_params', { request })
  if (setup) {
    command('set_control_mode', { mode: setup.control_mode })
    command('set_ghost_mode', { mode: setup.ghost_mode })
    command('set_speed', { multiplier: setup.speed_multiplier })
    command('update_observer_config', { config: setup.observer_config })
    setup.active_disturbances.forEach(config => command('apply_disturbance', { config }))
  }
  command('reset_simulation')
}

function run(name: string, args: Record<string, unknown>) {
  if (name === 'preview' || name === 'compute_roa_map_cmd' || name === 'start_auto_tuner') {
    // All three run in isolated, disposable workers and never change the live state.
    configure(args.params as ParamsResponse, args.status as StatusResponse)
    if (name === 'compute_roa_map_cmd') return command(name, args)
    if (name === 'start_auto_tuner') {
      return JSON.parse(engine.tune(JSON.stringify(args), (event: string, data: string) => {
        send(event, JSON.parse(data))
      }))
    }
    const dt = params.simulation.time_step
    const count = Math.min(20000, Math.round(Number(args.seconds) / dt))
    const initial = command<TelemetrySample>('sample')
    const samples = JSON.parse(engine.advance(count, Math.ceil(count / 500))) as TelemetrySample[]
    return [initial, ...samples]
  }

  if (name === 'initialize') {
    params = command('get_params')
    if (args.params) {
      configure(args.params as ParamsResponse, args.status as StatusResponse)
    } else {
      // Start the standalone lab at a visible angle. Desktop settings are independent.
      params.simulation = printedGeometry(params.simulation)
      params.simulation.initial_theta = Math.PI / 12
      configure(params)
    }
    updateStatus()
    return params
  }

  let value
  if (name === 'step_simulation') {
    const samples = JSON.parse(engine.advance(Number(args.steps), 1)) as TelemetrySample[]
    send('telemetry-batch', samples)
    value = samples[samples.length - 1]
  } else {
    value = command(name, args)
    if (name.startsWith('get_') || name === 'sample') return value
    if (name === 'grab_end') previous = performance.now()
    if (name === 'update_params') {
      params = value as ParamsResponse
      send('params-update', params)
    }
    if (['reset_simulation', 'grab_update', 'grab_end', 'set_ghost_mode'].includes(name)) {
      send('telemetry-batch', [command('sample')])
    }
  }
  updateStatus()
  return value
}

self.onmessage = async ({ data }) => {
  const { id, name, args } = data
  try {
    await ready
    engine ??= new Engine()
    const result = run(name, args)
    self.postMessage({ id, result })
  } catch (error) {
    self.postMessage({ id, error: String(error) })
  }
}
