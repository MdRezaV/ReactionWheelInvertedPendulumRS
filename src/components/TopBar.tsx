import { useRef } from 'react'
import { Box, ChartNoAxesCombined, ChevronDown, CircleHelp, Cpu, Download, FileJson,
  FileSpreadsheet, FolderOpen, SlidersVertical, Ruler, X } from 'lucide-react'
import type { useSimulation } from '../hooks/useSimulation'
import { exportGeometry } from '../utils/exportGeometry'
import Popover from './Popover'

export type View = 'simulation' | 'hardware' | 'analysis' | 'tuning'
const views = [
  ['simulation', 'Simulation', Box],
  ['hardware', 'Hardware', Cpu],
  ['analysis', 'Analysis', ChartNoAxesCombined],
  ['tuning', 'Auto-tuner', SlidersVertical],
] as const

export default function TopBar({ activeView, onViewChange, sim, hilConnected, estop, onGeometry }: {
  onGeometry: () => void
  activeView: View
  onViewChange: (view: View) => void
  sim: ReturnType<typeof useSimulation>
  hilConnected: boolean
  estop: () => void
}) {
  const input = useRef<HTMLInputElement>(null)
  const help = useRef<HTMLDialogElement>(null)
  return <header className="masthead">
    <div className="brand" title="Reaction Wheel Inverted Pendulum">
      <img src="/mark.svg" width="34" height="34" alt="" />
      <span>RWIP <b>Control Lab</b></span>
    </div>
    <nav aria-label="Workspace">
      {views.map(([key, title, Icon]) => <button key={key}
        aria-current={key === activeView ? 'page' : undefined}
        onClick={() => key !== activeView && onViewChange(key)}>
        <Icon size={17} />{title}
        {key === 'hardware' && hilConnected && <i className="status-dot green" />}
      </button>)}
    </nav>
    <div className="header-buttons">
      {hilConnected && <button className="danger-btn" onClick={estop}>E-stop</button>}
      <button className="button" aria-label="STL data" title="STL measurements" onClick={onGeometry}>
        <Ruler size={17}/><span>STL data</span>
      </button>
      <Popover label="Export and configuration" className="button" button={<><Download size={16}/><span>Export</span><ChevronDown size={14}/></>}>
        {close => <>
          <button onClick={() => { sim.exportCsv(); close() }}><FileSpreadsheet size={16}/>Export telemetry CSV</button>
          <button onClick={() => { exportGeometry('csv'); close() }}><FileSpreadsheet size={16}/>STL measurements CSV</button>
          <button onClick={() => { exportGeometry('json'); close() }}><FileJson size={16}/>STL measurements JSON</button>
          <hr/>
          <button onClick={() => { sim.saveSnapshot(); close() }}><FileJson size={16}/>Save config JSON</button>
          <button disabled={hilConnected} onClick={() => { input.current?.click(); close() }}><FolderOpen size={16}/>Load config JSON</button>
        </>}
      </Popover>
      <input ref={input} hidden type="file" accept=".json,application/json" onChange={event => {
        const f = event.target.files?.[0]
        if (f) sim.loadSnapshot(f)
        event.target.value = ''
      }}/>
      <button title="Lab guide and shortcuts" aria-label="Lab guide and shortcuts" className="icon-btn help" onClick={() => help.current?.showModal()}>
        <CircleHelp size={20}/>
      </button>
    </div>
    <dialog ref={help} className="guide" aria-labelledby="guide-title" onClick={e => {
      if (e.target === e.currentTarget) help.current?.close()
    }}>
      <article>
        <div className="row-title"><h2 id="guide-title">Reaction wheel inverted pendulum</h2>
          <button className="icon-btn" aria-label="Close guide" onClick={() => help.current?.close()}><X size={18}/></button>
        </div>
        <p>Choose a controller and initial conditions, then start the simulation. The plots preview a separate run until you start or step. CSV exports contain recorded samples only.</p>
        <p>Under Physics, use Fast for live playback or Precision for a more accurate trajectory. The time step sets how often the simulated controller updates. Region of attraction maps and auto-tuning use RK5 at either setting.</p>
        <p>Switch between 3D and 2D without resetting the simulation. Drag the 3D background to orbit. Scroll or pinch to zoom. Drag the arm to reposition it or give it a push. Select a part label to inspect its mesh.</p>
        <p>The white parts follow the original STL dimensions, including the 140 mm wheel and 130.19 mm pivot spacing. Open STL data to review measurements and apply them to the simulation. The stand and hardware illustrate the assembly. Edit the mathematical model independently under Physics.</p>
        <dl>{[['Start or pause', 'Space'], ['Reset', 'R'], ['Step once', '.'], ['Hardware emergency stop', 'Esc / Space']].map(([key, value]) =>
          <div key={key}><dt>{key}</dt><dd><kbd>{value}</kbd></dd></div>)}</dl>
      </article>
    </dialog>
  </header>
}
