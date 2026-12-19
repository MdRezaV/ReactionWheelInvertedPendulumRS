import { matchesPrint } from '../model/geometry'
import { Check, ChevronDown, Pause, Play, RotateCcw, Square, StepForward, Ruler, Timer } from 'lucide-react'
import type { useSimulation } from '../hooks/useSimulation'
import Popover from './Popover'

export default function Transport({ sim, onGeometry }: { sim: ReturnType<typeof useSimulation>; onGeometry?: () => void }) {
  const p = sim.params?.simulation
  const running = sim.status?.status === 'running'
  const paused = sim.status?.status === 'paused'
  const time = sim.latest?.time ?? sim.status?.time ?? 0
  const speed = sim.status?.speed_multiplier ?? 1
  const run = running ? sim.pause : paused ? sim.resume : sim.start
  const label = running ? 'Pause' : paused ? 'Resume' : 'Start'
  return <div className="transport" role="group" aria-label="Simulation controls">
    <button className="button primary" title={label + ' simulation (Space)'} onClick={run}>
      {running ? <Pause size={15} fill="currentColor"/> : <Play size={15} fill="currentColor"/>}{label}
    </button>
    <button className="icon-btn" title="Stop simulation" disabled={!running && !paused} onClick={sim.stop}><Square size={16}/></button>
    <button className="icon-btn" title="Reset to initial conditions (R)" onClick={sim.reset}><RotateCcw size={16}/><span>Reset</span></button>
    <button className="icon-btn" title="Step once (.)" onClick={() => sim.step(1)}><StepForward size={17}/><span>Step</span></button>
    <div className="vr"/>
    <Popover above label="Playback speed and stepping" className="button plain speed" button={<>{speed}× <ChevronDown size={14}/></>}>
      {close => <div className="speed-menu">
        {[.25, .5, 1, 2, 5].map(v => <button key={v} onClick={() => { sim.setSpeed(v); close() }}>
          {v}× {v === speed && <Check size={14}/>}
        </button>)}
        <hr/>
        <button onClick={() => { sim.step(10); close() }}>Step +10</button>
      </div>}
    </Popover>
    <div className="vr"/>
    <div className="timer" title="Simulation time"><Timer size={16}/><span>{time.toFixed(3)} s</span></div>
    {onGeometry && p && <div className="solver">
      <button onClick={onGeometry} title="Compare simulation and STL measurements">
        <Ruler size={16}/>{matchesPrint(p) ? 'STL geometry' : 'Custom geometry'}
        <span>L {(p.pendulum_length * 1000).toFixed(2)} mm</span>
        <span>R {Number((p.wheel_outer_radius * 1000).toFixed(2))} mm</span>
      </button>
      <div className="vr"/>
      <span className="solver-type" title="Change solver in Physics">{p.solver === 'rk5' ? 'RK5' : 'Fast'}</span>
      <span>{Number((p.time_step * 1000).toFixed(3))} ms step</span>
    </div>}
  </div>
}
