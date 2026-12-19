import { useCallback, useEffect, useState } from 'react'
import { useSimulation } from './hooks/useSimulation'
import { useHil } from './hooks/useHil'
import Transport from './components/Transport'
import TopBar from './components/TopBar'
import InspectorSidebar from './components/InspectorSidebar'
import HilSidebar from './components/HilSidebar'
import TelemetryStrip from './components/TelemetryStrip'
import { desktop } from './api/tauri'
import PendulumViewport from './components/PendulumViewport'
import AnalysisView from './components/AnalysisView'
import AutoTunerView from './components/AutoTunerView'
import GeometryDialog from './components/GeometryDialog'
import ToastLog from './components/ToastLog'

export default function App() {
  const [activeView, setActiveView] = useState<'simulation' | 'hardware' | 'analysis' | 'tuning'>(() => {
    try {
      const saved = localStorage.getItem('rwip_active_view')
      if (saved === 'simulation' || saved === 'hardware' || saved === 'analysis' || saved === 'tuning') {
        return saved
      }
    } catch {}
    return 'simulation'
  })
  const [geometryOpen, setGeometryOpen] = useState(false)
  const showGeometry = useCallback(() => setGeometryOpen(true), [])
  const sim = useSimulation()
  const hil = useHil(sim.pushToast)
  const hardware = activeView === 'hardware'
  const connected = hil.hilStatus.connected

  const handleViewChange = useCallback(
    (view: 'simulation' | 'hardware' | 'analysis' | 'tuning') => {
      setActiveView(view)
      try {
        localStorage.setItem('rwip_active_view', view)
      } catch {}
      if (view === 'tuning') {
        sim.pause()
      } else {
        sim.stopAutoTuner()
      }
      if (view === 'hardware') {
        sim.pause()
        hil.refreshPorts()
      }
    },
    [sim, hil],
  )

  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      const target = e.target as HTMLElement | null
      const inHilMode = activeView === 'hardware' || hil.hilStatus.connected
      const isTextEntry = Boolean(
        target &&
          (target.tagName === 'TEXTAREA' ||
            target.tagName === 'SELECT' ||
            target.isContentEditable ||
            (target instanceof HTMLInputElement &&
              target.type !== 'range' &&
              target.type !== 'checkbox')),
      )

      if (e.code === 'Escape' && (hil.hilStatus.connected || hil.hilStatus.motor_enabled)) {
        e.preventDefault()
        hil.estop()
        return
      }

      if (e.code === 'Space' && inHilMode && !isTextEntry) {
        e.preventDefault()
        if (hil.hilStatus.connected || hil.hilStatus.motor_enabled) {
          hil.estop()
        }
        return
      }

      if (inHilMode || activeView !== 'simulation' || e.ctrlKey || e.metaKey || e.altKey ||
        document.querySelector('dialog[open]')) return
      if (
        target &&
        (target.tagName === 'INPUT' ||
          target.tagName === 'SELECT' ||
          target.tagName === 'TEXTAREA' ||
          target.isContentEditable)
      ) {
        return
      }
      if (e.code === 'Space') {
        e.preventDefault()
        const st = sim.status?.status
        if (st === 'running') sim.pause()
        else if (st === 'paused') sim.resume()
        else sim.start()
      } else if (e.key === 'r' || e.key === 'R') {
        e.preventDefault()
        sim.reset()
      } else if (e.key === '.') {
        e.preventDefault()
        sim.step(1)
      }
    }
    window.addEventListener('keydown', onKeyDown)
    return () => window.removeEventListener('keydown', onKeyDown)
  }, [activeView, sim, hil])

  return (
    <div className="lab-shell">
      <TopBar onGeometry={showGeometry} activeView={activeView} onViewChange={handleViewChange} sim={sim}
        hilConnected={connected} estop={hil.estop}/>

      {(activeView === 'simulation' || hardware) && (
        <main className={'bench' + (hardware ? ' hil' : '')}>
          {!hardware ? (
          <InspectorSidebar
            onApplyPreset={sim.applyPreset}
            onReloadSettings={sim.reloadSettings}
            hilConnected={connected}
            onGeometry={showGeometry}
            status={sim.status}
            params={sim.params}
            onSetMode={sim.setControlMode}
            onSetGhostMode={sim.setGhostMode}
            onUpdateObserverConfig={sim.updateObserverConfig}
            manualOverride={sim.manualOverride}
            onSetManualVoltage={sim.setManualVoltage}
            onUpdateParams={sim.updateParams}
            onApplyDisturbance={sim.applyDisturbance}
            onClearDisturbance={sim.clearDisturbance}
          />

          ) : (
          <HilSidebar
            latest={sim.latest}
            control={sim.params?.control}
            onApplyControl={(control) => sim.updateParams({ control })}
            ports={hil.ports}
            hilStatus={hil.hilStatus}
            busy={hil.busy}
            controlMode={sim.status?.control_mode ?? 'manual'}
            swingUpMethod={sim.params?.control.swing_up_method ?? 'energy'}
            onRefreshPorts={hil.refreshPorts}
            onConnect={hil.connect}
            onDisconnect={hil.disconnect}
            onSetMotorEnabled={hil.setMotorEnabled}
            onSetManualVoltage={hil.setManualVoltage}
            onSetDeadzoneVoltage={hil.setDeadzoneVoltage}
            onCalibrateOffset={hil.calibrateOffset}
            onResetOffset={hil.resetOffset}
            onSetInversions={hil.setInversions}
            onSetAutoDriftAdjust={hil.setAutoDriftAdjust}
            onSetAutoZeroDown={hil.setAutoZeroDown}
            onStartAutoCalibrate={hil.startAutoCalibrate}
            onCancelAutoCalibrate={hil.cancelAutoCalibrate}
            onEstop={hil.estop}
            onApplyVelocityCalibration={hil.applyVelocityCalibration}
            onFit360Calibration={hil.fit360Calibration}
            onClearNonlinearCalibration={hil.clearNonlinearCalibration}
            onResetVelocityEstimator={hil.resetVelocityEstimator}
            onSetControlMode={sim.setControlMode}
            onSetSwingUpMethod={(method) => {
              if (!sim.params) return
              sim.updateParams({
                control: { ...sim.params.control, swing_up_method: method },
              })
            }}
          />

          )}
          <PendulumViewport {...{sim, hardware, connected}}/>
          <TelemetryStrip {...{sim, hardware, connected}}/>
          {!hardware && !connected && <Transport sim={sim} onGeometry={showGeometry}/>}
        </main>
      )}

      {activeView === 'analysis' && <AnalysisView key={JSON.stringify(sim.params)} />}

      {activeView === 'tuning' && (
        <AutoTunerView
          tuningProgress={sim.tuningProgress}
          tuningResponse={sim.tuningResponse}
          controlParams={sim.params?.control ?? null}
          onStartTuner={(t) => sim.startAutoTuner(t)}
          onStopTuner={sim.stopAutoTuner}
          onUpdateParams={sim.updateParams}
        />
      )}

      {(hardware || (activeView === 'simulation' && connected)) && (
        <footer className="statusbar">
          <div><i className={'status-dot ' + (connected ? 'green' : '')}/>
            {connected ? hil.hilStatus.port : 'Hardware offline'}
            <span className="vr"/>AS5600
            <span className="vr"/>{hil.hilStatus.loop_hz.toFixed(0)} Hz
          </div>
          <div>{!desktop ? 'Connect a Pico in the desktop app' : connected ? 'Esc or Space for emergency stop' : 'Select a serial port to connect'}</div>
        </footer>
      )}
      {geometryOpen && <GeometryDialog sim={sim} connected={connected} onDismiss={() => setGeometryOpen(false)}/>}
      <ToastLog toasts={sim.toasts} onDismiss={sim.dismissToast} />
    </div>
  )
}
