import { printedGeometry } from '../model/geometry'
import { DEFAULT_HARDWARE_LQR } from '../utils/hardwareLqr'
import { useCallback, useEffect, useRef, useState } from 'react'
import { api, events } from '../api/tauri'
import type {
  ControlMode,
  DisturbanceConfig,
  ObserverConfig,
  ParamsResponse,
  ParamsUpdateRequest,
  StatusResponse,
  TelemetrySample,
  TuningProgressEvent,
  TuningStepResponseEvent,
  TuningTarget,
} from '../types/simulation'
import { type LabPreset, exportTelemetryCsv, downloadJsonSnapshot } from '../utils/presets'

const MAX_BUFFER_LEN = 12000

const DEFAULT_PARAMS: ParamsResponse = {
  simulation: {
    pendulum_mass: 1.0,
    pendulum_length: 0.3,
    pendulum_com_length: null,
    pendulum_inertia: null,
    wheel_mass: 0.25,
    wheel_inner_radius: 0.02,
    wheel_outer_radius: 0.07,
    wheel_inertia: null,
    damping: 0.001,
    wheel_damping: 0.0005,
    gravity: 9.81,
    solver: 'fast',
    time_step: 0.001,
    max_voltage: 12.0,
    motor_resistance: 1.2,
    motor_inductance: 0.0005,
    motor_constant: 0.347,
    motor_rotor_inertia: 5e-5,
    motor_viscous_friction: 0.001,
    gear_ratio: 1.0,
    initial_theta: 0.05,
    initial_theta_dot: 0.0,
    initial_phi: 0.0,
    initial_phi_dot: 0.0,
    initial_current: 0.0,
  },
  control: {
    hardware_lqr: DEFAULT_HARDWARE_LQR,
    db_top_deg: 5.0,
    db_band_deg: 0.1,
    db_angle_gain: 180.0,
    db_rate_gain: 28.0,
    db_wheel_gain: 0.5,
    db_filter_ms: 7.0,
    db_learn_deg_s: 5.0,
    pid_kp: 15.0,
    pid_ki: 0.2,
    pid_kd: 2.5,
    lqr_q_theta: 6400.0,
    lqr_q_theta_dot: 152.22562,
    lqr_q_phi_dot: 0.341056,
    lqr_q_current: 1.44,
    lqr_r: 1.0,
    energy_swing_up_gain: 1.2,
    smc_c1: 10.0,
    smc_c2: 5.0,
    smc_c3: 1.0,
    smc_k: 2.0,
    smc_eta: 0.5,
    smc_boundary: 0.05,
    upright_angle_threshold: 0.35,
    upright_velocity_threshold: 2.0,
    manual_voltage: 0.0,
    swing_up_method: 'energy',
    pfl_kp: 5.0,
    pfl_kd: 2.0,
    swing_up_max_wheel_speed: 34.56,
    zero_velocity_swing_gain: 8.0,
    zero_velocity_impulse_duration: 0.05,
    lqi_q_integral: 500.0,
    mpc_horizon: 20,
    mpc_dt: 0.01,
  },
}

const DEFAULT_OBSERVER: ObserverConfig = {
  mode: 'none',
  use_feedback: false,
  theta_noise_std: 0.002,
  phi_noise_std: 0.01,
  encoder_bits: 12,
}

const DEFAULT_STATUS: StatusResponse = {
  status: 'stopped',
  time: 0,
  control_mode: 'none',
  warnings: [],
  speed_multiplier: 1.0,
  active_disturbances: [],
  ghost_mode: null,
  observer_config: DEFAULT_OBSERVER,
}

export interface ToastItem {
  id: string
  message: string
  kind: 'error' | 'warning'
}

export function useSimulation() {
  const [status, setStatus] = useState<StatusResponse | null>(DEFAULT_STATUS)
  const statusRef = useRef(status)
  statusRef.current = status
  const [params, setParams] = useState<ParamsResponse | null>(DEFAULT_PARAMS)
  const [latest, setLatest] = useState<TelemetrySample | null>(null)
  const [tuningProgress, setTuningProgress] = useState<TuningProgressEvent | null>(null)
  const [tuningResponse, setTuningResponse] = useState<TuningStepResponseEvent | null>(null)
  const [manualOverride, setManualOverride] = useState<number | null>(null)
  const clearManualOverride = useCallback(() => setManualOverride(null), [])
  const [toasts, setToasts] = useState<ToastItem[]>([])

  const bufferRef = useRef<TelemetrySample[]>([])
  const latestRef = useRef<TelemetrySample | null>(null)
  const frameListeners = useRef(new Set<(sample: TelemetrySample) => void>())
  const onFrame = useCallback((listener: (sample: TelemetrySample) => void) => {
    frameListeners.current.add(listener)
    return () => { frameListeners.current.delete(listener) }
  }, [])

  const pushToast = useCallback((message: string, kind: 'error' | 'warning' = 'error') => {
    const id = `${Date.now()}-${Math.random().toString(36).slice(2, 7)}`
    setToasts((prev) => [...prev.slice(-4), { id, message, kind }])
  }, [])

  const dismissToast = useCallback((id: string) => {
    setToasts((prev) => prev.filter((t) => t.id !== id))
  }, [])

  const clearBuffer = useCallback(() => {
    bufferRef.current = []
    latestRef.current = null
    setLatest(null)
  }, [])

  const getBuffer = useCallback(() => bufferRef.current, [])

  useEffect(() => {
    let mounted = true
    let redraw = 0, lastDisplay = 0
    // Keep every solver sample and feed the viewport directly. Coalesce UI
    // updates when the WebView receives several batches in a single frame.
    function publish(now: number) {
      if (now - lastDisplay < 32) {
        redraw = requestAnimationFrame(publish)
        return
      }
      lastDisplay = now
      redraw = 0
      setLatest(latestRef.current)
    }
    const unlisteners: Array<() => void> = []

    const init = async () => {
      try {
        const [st, pr] = await Promise.all([api.getStatus(), api.getParams()])
        if (mounted) {
          setStatus(st)
          setParams(pr)
        }
      } catch (err) {
        if (mounted) {
          pushToast(`Failed to connect to simulation core: ${String(err)}`)
        }
      }

      if (!mounted) return
      const u1 = await events.onTelemetryBatch((samples) => {
        if (!mounted || samples.length === 0) return
        const buf = bufferRef.current
        for (const s of samples) {
          const prev = buf[buf.length - 1]
          if (prev && s.time < prev.time) buf.length = 0
          if (prev && s.time === prev.time) buf.pop()
          buf.push(s)
        }
        if (buf.length > MAX_BUFFER_LEN) {
          buf.splice(0, buf.length - MAX_BUFFER_LEN)
        }
        const last = samples[samples.length - 1]
        latestRef.current = last
        for (const listener of frameListeners.current) listener(last)
        if (!redraw) redraw = requestAnimationFrame(publish)
      })
      const u2 = await events.onStatusUpdate((st) => {
        if (mounted) setStatus(st)
      })
      const u3 = await events.onParamsUpdate((pr) => {
        if (mounted) setParams(pr)
      })
      const u4 = await events.onTuningProgress((prog) => {
        if (mounted) setTuningProgress(prog)
      })
      const u5 = await events.onTuningStepResponse((resp) => {
        if (mounted) setTuningResponse(resp)
      })

      unlisteners.push(u1, u2, u3, u4, u5)
      if (!mounted) unlisteners.forEach(stop => stop())
    }

    init()
    return () => {
      mounted = false
      cancelAnimationFrame(redraw)
      for (const u of unlisteners) u()
    }
  }, [pushToast])

  const start = useCallback(async () => {
    try {
      setStatus(await api.start())
    } catch (e) {
      pushToast(String(e))
    }
  }, [pushToast])

  const stop = useCallback(async () => {
    try {
      setStatus(await api.stop())
    } catch (e) {
      pushToast(String(e))
    }
  }, [pushToast])

  const pause = useCallback(async () => {
    try {
      setStatus(await api.pause())
    } catch (e) {
      pushToast(String(e))
    }
  }, [pushToast])

  const resume = useCallback(async () => {
    try {
      setStatus(await api.resume())
    } catch (e) {
      pushToast(String(e))
    }
  }, [pushToast])

  const reset = useCallback(async () => {
    try {
      clearBuffer()
      setStatus(await api.reset())
      setManualOverride(null)
    } catch (e) {
      pushToast(String(e))
    }
  }, [clearBuffer, pushToast])

  const step = useCallback(
    async (steps: number) => {
      try {
        await api.step(steps)
      } catch (e) {
        pushToast(String(e))
      }
    },
    [pushToast],
  )

  const setControlMode = useCallback(
    async (mode: ControlMode) => {
      try {
        setStatus(await api.setControlMode(mode))
        setManualOverride(null)
      } catch (e) {
        pushToast(String(e))
      }
    },
    [pushToast],
  )

  const setManualVoltage = useCallback(
    async (voltage: number) => {
      try {
        setManualOverride(voltage)
        await api.setManualVoltage(voltage)
      } catch (e) {
        setManualOverride(null)
        pushToast(String(e))
      }
    },
    [pushToast],
  )

  const setSpeed = useCallback(
    async (multiplier: number) => {
      try {
        setStatus(await api.setSpeed(multiplier))
      } catch (e) {
        pushToast(String(e))
      }
    },
    [pushToast],
  )

  const updateParams = useCallback(
    async (req: ParamsUpdateRequest) => {
      try {
        setParams(await api.updateParams(req))
        if (req.simulation && statusRef.current?.status === 'stopped' &&
          !(latestRef.current?.time || statusRef.current.time)) {
          setStatus(await api.reset())
          setManualOverride(null)
        }
      } catch (e) {
        pushToast(`Parameter update rejected: ${String(e)}`)
      }
    },
    [pushToast],
  )

  const applyPrintedGeometry = useCallback(async () => {
    if (!params) throw new Error('Waiting for simulation parameters')
    const result = await api.updateParams({ simulation: printedGeometry(params.simulation) })
    setParams(result)
    clearBuffer()
    setStatus(await api.reset())
    setManualOverride(null)
  }, [params, clearBuffer])

  const applyDisturbance = useCallback(
    async (config: DisturbanceConfig) => {
      try {
        setStatus(await api.applyDisturbance(config))
      } catch (e) {
        pushToast(String(e))
      }
    },
    [pushToast],
  )

  const clearDisturbance = useCallback(
    async (id: string | null = null) => {
      try {
        setStatus(await api.clearDisturbance(id))
      } catch (e) {
        pushToast(String(e))
      }
    },
    [pushToast],
  )

  const startAutoTuner = useCallback(
    async (target: TuningTarget, initialAngle?: number) => {
      try {
        await api.startAutoTuner(target, initialAngle)
      } catch (e) {
        pushToast(String(e))
      }
    },
    [pushToast],
  )

  const stopAutoTuner = useCallback(async () => {
    try {
      await api.stopAutoTuner()
      setTuningProgress(p => p?.status === 'running' ? { ...p, status: 'idle' } : p)
    } catch (e) {
      pushToast(String(e))
    }
  }, [pushToast])

  const setGhostMode = useCallback(
    async (mode: ControlMode | null) => {
      try {
        setStatus(await api.setGhostMode(mode))
      } catch (e) {
        pushToast(String(e))
      }
    },
    [pushToast],
  )

  const updateObserverConfig = useCallback(
    async (config: ObserverConfig) => {
      try {
        setStatus(await api.updateObserverConfig(config))
      } catch (e) {
        pushToast(String(e))
      }
    },
    [pushToast],
  )

  const applyPreset = useCallback(
    async (preset: LabPreset) => {
      if (!params) return
      const nextSim = { ...DEFAULT_PARAMS.simulation, solver: params.simulation.solver, ...preset.simulation }
      const nextCtrl = { ...DEFAULT_PARAMS.control, ...preset.control }
      await updateParams({ simulation: nextSim, control: nextCtrl })
      await setControlMode(preset.mode)
      await reset()
    },
    [params, reset, setControlMode, updateParams],
  )

  const exportCsv = useCallback(() => {
    if (bufferRef.current.length === 0) {
      pushToast('No telemetry samples recorded yet', 'warning')
      return
    }
    exportTelemetryCsv(bufferRef.current)
  }, [pushToast])

  const saveSnapshot = useCallback(() => {
    if (!params) return
    downloadJsonSnapshot(params, status?.control_mode ?? 'none')
  }, [params, status?.control_mode])

  const loadSnapshot = useCallback(
    async (file: File) => {
      try {
        const text = await file.text()
        const parsed = JSON.parse(text)
        if (parsed.simulation && parsed.control) {
          await updateParams({ simulation: parsed.simulation, control: parsed.control })
        }
        if (parsed.control_mode) {
          await setControlMode(parsed.control_mode)
        }
        await reset()
      } catch (e) {
        pushToast(`Invalid snapshot file: ${String(e)}`)
      }
    },
    [pushToast, reset, setControlMode, updateParams],
  )

  const reloadSettings = useCallback(async () => {
    try {
      const resp = await api.reloadSettings()
      setParams(resp)
    } catch (e) {
      pushToast(`Failed to reload settings: ${String(e)}`)
    }
  }, [pushToast])

  return {
    status,
    pushToast,
    params,
    latest,
    latestRef,
    onFrame,
    getBuffer,
    clearBuffer,
    tuningProgress,
    tuningResponse,
    toasts,
    dismissToast,
    start,
    stop,
    pause,
    resume,
    reset,
    step,
    setControlMode,
    setManualVoltage,
    manualOverride,
    clearManualOverride,
    setSpeed,
    updateParams,
    applyPrintedGeometry,
    applyDisturbance,
    clearDisturbance,
    startAutoTuner,
    stopAutoTuner,
    setGhostMode,
    updateObserverConfig,
    applyPreset,
    exportCsv,
    saveSnapshot,
    loadSnapshot,
    reloadSettings,
  }
}
