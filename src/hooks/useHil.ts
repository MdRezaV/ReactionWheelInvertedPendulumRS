import { useCallback, useEffect, useState } from 'react'
import { api, events, desktop } from '../api/tauri'
import type { HilPortInfo, HilStatus } from '../types/simulation'

const DEFAULT_HIL_STATUS: HilStatus = {
  connected: false,
  port: null,
  motor_enabled: false,
  manual_voltage: 0,
  deadzone_voltage: 4.5,
  max_voltage: 12,
  offset_rad: 0,
  invert_sensor: false,
  invert_motor: false,
  auto_drift_adjust: false,
  auto_zero_down: true,
  raw_angle: 0,
  raw_deg: 0,
  calibrated_deg: 0,
  corrected_deg: null,
  zero_bias_deg: 0,
  falling: false,
  theta_rad: 0,
  theta_dot: 0,
  magnet_detected: false,
  magnet_too_weak: false,
  magnet_too_strong: false,
  agc: 0,
  magnitude: 0,
  applied_voltage: 0,
  loop_hz: 0,
  identification: { windows: 0, motor: 0, gravity: 0, score: 0, ready: false },
  reaction_torque: null,
  residual_torque: null,
  crossings: 0,
  harmonics: [0, 0, 0, 0, 0, 0, 0, 0],
  raw_up_deg: null,
  raw_down_deg: null,
  vel_est_down_deg: null,
  vel_est_down_samples: 0,
  vel_est_up_deg: null,
  vel_est_up_samples: 0,
  vel_est_up_neg_samples: 0,
  vel_est_up_pos_samples: 0,
  nonlinear_cal_active: false,
  nonlinear_peak_deg: 0,
  nonlinear_rms_deg_s2: null,
  fit_360_ready: false,
  fit_360_coverage_pct: 0,
  fit_360_bin_mask: 0,
  auto_cal_active: false,
  auto_cal_stage: '',
  last_error: null,
}

export function useHil(onError?: (message: string) => void) {
  const [ports, setPorts] = useState<HilPortInfo[]>([])
  const [hilStatus, setHilStatus] = useState<HilStatus>(DEFAULT_HIL_STATUS)
  const [busy, setBusy] = useState(false)

  const refreshPorts = useCallback(async () => {
    if (!desktop) return []
    try {
      const list = await api.hilListPorts()
      setPorts(list)
      return list
    } catch (e) {
      onError?.(`Failed to list serial ports: ${e}`)
      return []
    }
  }, [onError])

  useEffect(() => {
    if (!desktop) return
    refreshPorts()
    api.hilGetStatus().then(setHilStatus).catch(() => {})

    let cancelled = false
    let unlisten: (() => void) | null = null
    events.onHilStatus((st) => setHilStatus(st)).then((fn) => {
      if (cancelled) fn()
      else unlisten = fn
    })
    return () => {
      cancelled = true
      unlisten?.()
    }
  }, [refreshPorts])

  const connect = useCallback(
    async (portName: string) => {
      setBusy(true)
      try {
        const st = await api.hilConnect(portName)
        setHilStatus(st)
      } catch (e) {
        onError?.(String(e))
      } finally {
        setBusy(false)
      }
    },
    [onError],
  )

  const disconnect = useCallback(async () => {
    setBusy(true)
    try {
      const st = await api.hilDisconnect()
      setHilStatus(st)
    } catch (e) {
      onError?.(String(e))
    } finally {
      setBusy(false)
    }
  }, [onError])

  const setMotorEnabled = useCallback(
    async (enabled: boolean) => {
      try {
        const st = await api.hilSetMotorEnabled(enabled)
        setHilStatus(st)
      } catch (e) {
        onError?.(String(e))
      }
    },
    [onError],
  )

  const setManualVoltage = useCallback(
    async (voltage: number) => {
      try {
        const st = await api.hilSetManualVoltage(voltage)
        setHilStatus(st)
      } catch (e) {
        onError?.(String(e))
      }
    },
    [onError],
  )

  const setDeadzoneVoltage = useCallback(
    async (voltage: number) => {
      try {
        const st = await api.hilSetDeadzoneVoltage(voltage)
        setHilStatus(st)
      } catch (e) {
        onError?.(String(e))
      }
    },
    [onError],
  )

  const calibrateOffset = useCallback(
    async (targetDeg: number) => {
      try {
        const st = await api.hilCalibrateOffset(targetDeg)
        setHilStatus(st)
      } catch (e) {
        onError?.(String(e))
      }
    },
    [onError],
  )

  const resetOffset = useCallback(async () => {
    try {
      const st = await api.hilResetOffset()
      setHilStatus(st)
    } catch (e) {
      onError?.(String(e))
    }
  }, [onError])

  const setInversions = useCallback(
    async (invertSensor: boolean, invertMotor: boolean) => {
      try {
        const st = await api.hilSetInversions(invertSensor, invertMotor)
        setHilStatus(st)
      } catch (e) {
        onError?.(String(e))
      }
    },
    [onError],
  )

  const setAutoDriftAdjust = useCallback(
    async (enabled: boolean) => {
      try {
        const st = await api.hilSetAutoDriftAdjust(enabled)
        setHilStatus(st)
      } catch (e) {
        onError?.(String(e))
      }
    },
    [onError],
  )

  const setAutoZeroDown = useCallback(
    async (enabled: boolean) => {
      try {
        const st = await api.hilSetAutoZeroDown(enabled)
        setHilStatus(st)
      } catch (e) {
        onError?.(String(e))
      }
    },
    [onError],
  )

  const startAutoCalibrate = useCallback(async () => {
    try {
      const st = await api.hilStartAutoCalibrate()
      setHilStatus(st)
    } catch (e) {
      onError?.(String(e))
    }
  }, [onError])

  const cancelAutoCalibrate = useCallback(async () => {
    try {
      const st = await api.hilCancelAutoCalibrate()
      setHilStatus(st)
    } catch (e) {
      onError?.(String(e))
    }
  }, [onError])

  const estop = useCallback(async () => {
    try {
      const st = await api.hilEstop()
      setHilStatus(st)
    } catch (e) {
      onError?.(String(e))
    }
  }, [onError])

  const applyVelocityCalibration = useCallback(
    async (useDown: boolean, useUp: boolean) => {
      try {
        const st = await api.hilApplyVelocityCalibration(useDown, useUp)
        setHilStatus(st)
      } catch (e) {
        onError?.(String(e))
      }
    },
    [onError],
  )

  const fit360Calibration = useCallback(async () => {
    setBusy(true)
    try {
      const st = await api.hilFit360Calibration()
      setHilStatus(st)
    } catch (e) {
      onError?.(String(e))
    } finally {
      setBusy(false)
    }
  }, [onError])

  const clearNonlinearCalibration = useCallback(async () => {
    try {
      const st = await api.hilClearNonlinearCalibration()
      setHilStatus(st)
    } catch (e) {
      onError?.(String(e))
    }
  }, [onError])

  const resetVelocityEstimator = useCallback(async () => {
    try {
      const st = await api.hilResetVelocityEstimator()
      setHilStatus(st)
    } catch (e) {
      onError?.(String(e))
    }
  }, [onError])

  return {
    ports,
    hilStatus,
    busy,
    refreshPorts,
    connect,
    disconnect,
    setMotorEnabled,
    setManualVoltage,
    setDeadzoneVoltage,
    calibrateOffset,
    resetOffset,
    setInversions,
    setAutoDriftAdjust,
    setAutoZeroDown,
    startAutoCalibrate,
    cancelAutoCalibrate,
    estop,
    applyVelocityCalibration,
    fit360Calibration,
    clearNonlinearCalibration,
    resetVelocityEstimator,
  }
}
