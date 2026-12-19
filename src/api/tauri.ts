import { invoke as nativeInvoke } from '@tauri-apps/api/core'
import { listen as nativeListen, type UnlistenFn } from '@tauri-apps/api/event'
import type {
  ControlMode,
  DisturbanceConfig,
  HilPortInfo,
  HilStatus,
  LinearAnalysisResponse,
  LqrSuggestionResponse,
  ObserverConfig,
  ParamsResponse,
  ParamsUpdateRequest,
  RoaRequest,
  RoaResponse,
  StatusResponse,
  TelemetrySample,
  TuningProgressEvent,
  TuningStepResponseEvent,
  TuningTarget,
} from '../types/simulation'

import { browserInvoke, subscribe } from './browser'

export const desktop = '__TAURI_INTERNALS__' in window

function invoke<T>(name: string, args?: Record<string, unknown>) {
  if (desktop) return nativeInvoke<T>(name, args)
  if (name.startsWith('hil_')) return Promise.reject<T>(new Error('Serial hardware requires the desktop app.'))
  return browserInvoke<T>(name, args)
}

function listen<T>(name: string, fn: (event: { payload: T }) => void) {
  return desktop ? nativeListen<T>(name, fn) : subscribe<T>(name, fn)
}

export const api = {
  getStatus: () => invoke<StatusResponse>('get_status'),
  getParams: () => invoke<ParamsResponse>('get_params'),
  updateParams: (request: ParamsUpdateRequest) =>
    invoke<ParamsResponse>('update_params', { request }),

  start: () => invoke<StatusResponse>('start_simulation'),
  stop: () => invoke<StatusResponse>('stop_simulation'),
  pause: () => invoke<StatusResponse>('pause_simulation'),
  resume: () => invoke<StatusResponse>('resume_simulation'),
  reset: () => invoke<StatusResponse>('reset_simulation'),
  step: (steps: number) => invoke<TelemetrySample>('step_simulation', { steps }),

  setControlMode: (mode: ControlMode) =>
    invoke<StatusResponse>('set_control_mode', { mode }),
  setManualVoltage: (voltage: number) =>
    invoke<void>('set_manual_voltage', { voltage }),
  setSpeed: (multiplier: number) =>
    invoke<StatusResponse>('set_speed', { multiplier }),

  applyDisturbance: (config: DisturbanceConfig) =>
    invoke<StatusResponse>('apply_disturbance', { config }),
  clearDisturbance: (id: string | null = null) =>
    invoke<StatusResponse>('clear_disturbance', { id }),

  grabBegin: () => invoke<void>('grab_begin'),
  grabUpdate: (theta: number, thetaDot: number) =>
    invoke<void>('grab_update', { theta, thetaDot }),
  grabEnd: (thetaDot: number) => invoke<void>('grab_end', { thetaDot }),

  getLqrSuggestion: () => invoke<LqrSuggestionResponse>('get_lqr_suggestion'),
  startAutoTuner: (target: TuningTarget, initialAngle?: number) =>
    invoke<void>('start_auto_tuner', { target, initialAngle: initialAngle ?? null }),
  stopAutoTuner: () => invoke<void>('stop_auto_tuner'),

  setGhostMode: (mode: ControlMode | null) =>
    invoke<StatusResponse>('set_ghost_mode', { mode }),
  updateObserverConfig: (config: ObserverConfig) =>
    invoke<StatusResponse>('update_observer_config', { config }),
  getLinearAnalysis: () => invoke<LinearAnalysisResponse>('get_linear_analysis'),
  computeRoaMap: (request: RoaRequest) =>
    invoke<RoaResponse>('compute_roa_map_cmd', { request }),

  hilListPorts: () => invoke<HilPortInfo[]>('hil_list_ports'),
  hilGetStatus: () => invoke<HilStatus>('hil_get_status'),
  hilConnect: (portName: string) => invoke<HilStatus>('hil_connect', { portName }),
  hilDisconnect: () => invoke<HilStatus>('hil_disconnect'),
  hilSetMotorEnabled: (enabled: boolean) =>
    invoke<HilStatus>('hil_set_motor_enabled', { enabled }),
  hilSetManualVoltage: (voltage: number) =>
    invoke<HilStatus>('hil_set_manual_voltage', { voltage }),
  hilSetDeadzoneVoltage: (voltage: number) =>
    invoke<HilStatus>('hil_set_deadzone_voltage', { voltage }),
  hilCalibrateOffset: (targetDeg: number) =>
    invoke<HilStatus>('hil_calibrate_offset', { targetDeg }),
  hilResetOffset: () => invoke<HilStatus>('hil_reset_offset'),
  hilSetInversions: (invertSensor: boolean, invertMotor: boolean) =>
    invoke<HilStatus>('hil_set_inversions', { invertSensor, invertMotor }),
  hilSetAutoDriftAdjust: (enabled: boolean) =>
    invoke<HilStatus>('hil_set_auto_drift_adjust', { enabled }),
  hilSetAutoZeroDown: (enabled: boolean) =>
    invoke<HilStatus>('hil_set_auto_zero_down', { enabled }),
  hilStartAutoCalibrate: () => invoke<HilStatus>('hil_start_auto_calibrate'),
  hilCancelAutoCalibrate: () => invoke<HilStatus>('hil_cancel_auto_calibrate'),
  hilEstop: () => invoke<HilStatus>('hil_estop'),
  hilApplyVelocityCalibration: (useDown: boolean, useUp: boolean) =>
    invoke<HilStatus>('hil_apply_velocity_calibration', { useDown, useUp }),
  hilFit360Calibration: () => invoke<HilStatus>('hil_fit_360_calibration'),
  hilClearNonlinearCalibration: () => invoke<HilStatus>('hil_clear_nonlinear_calibration'),
  hilResetVelocityEstimator: () => invoke<HilStatus>('hil_reset_velocity_estimator'),
  reloadSettings: () => invoke<ParamsResponse>('reload_settings'),
}

export const events = {
  onTelemetryBatch: (cb: (samples: TelemetrySample[]) => void): Promise<UnlistenFn> =>
    listen<TelemetrySample[]>('telemetry-batch', (e) => cb(e.payload)),
  onStatusUpdate: (cb: (status: StatusResponse) => void): Promise<UnlistenFn> =>
    listen<StatusResponse>('status-update', (e) => cb(e.payload)),
  onParamsUpdate: (cb: (params: ParamsResponse) => void): Promise<UnlistenFn> =>
    listen<ParamsResponse>('params-update', (e) => cb(e.payload)),
  onTuningProgress: (cb: (progress: TuningProgressEvent) => void): Promise<UnlistenFn> =>
    listen<TuningProgressEvent>('tuning-progress', (e) => cb(e.payload)),
  onTuningStepResponse: (cb: (resp: TuningStepResponseEvent) => void): Promise<UnlistenFn> =>
    listen<TuningStepResponseEvent>('tuning-step-response', (e) => cb(e.payload)),
  onHilStatus: (cb: (status: HilStatus) => void): Promise<UnlistenFn> =>
    listen<HilStatus>('hil-status', (e) => cb(e.payload)),
}
