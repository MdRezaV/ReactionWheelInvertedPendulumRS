import { useEffect, useRef, useState } from 'react'
import { Check, Download, Ruler, X } from 'lucide-react'
import type { useSimulation } from '../hooks/useSimulation'
import { arm, rotor, mount, parts, matchesPrint, type Part } from '../model/geometry'

import { exportGeometry } from '../utils/exportGeometry'

const mm = (v: number) => Number(v.toFixed(2)) + ' mm'
const pitch = (v: number[]) => v.map(x => x.toFixed(2)).join(' × ') + ' mm'
const partData = { arm, rotor, mount }
const details = {
  arm: [
    ['Full beam height', mm(arm.height_mm)],
    ['Pivot to motor axis', mm(arm.pivot_spacing_mm)],
    ['Pivot to lower pin', mm(arm.pin_spacing_mm)],
    ['Pivot to top / bottom', arm.pivot_to_top_mm.toFixed(2) + ' / ' + mm(arm.pivot_to_bottom_mm)],
    ['Beam thickness', mm(arm.beam_thickness_mm)],
    ['Pivot bore', 'Ø ' + mm(arm.pivot_bore_diameter_mm)],
    ['Motor bore', 'Ø ' + mm(arm.motor_bore_diameter_mm)],
    ['Lower pin', 'Ø ' + mm(arm.pin_diameter_mm)],
    ['Center of mass from pivot', mm(arm.com_from_pivot_mm)],
    ['Pivot inertia / mass', arm.inertia_per_mass_mm2.toFixed(2) + ' mm²'],
  ],
  rotor: [
    ['Outer radius', mm(rotor.outer_radius_mm)],
    ['Inner rim radius', mm(rotor.rim_inner_radius_mm)],
    ['Rim width', mm(rotor.rim_width_mm)],
    ['Wheel thickness', mm(rotor.depth_mm)],
    ['Shaft bore', 'Ø ' + mm(rotor.shaft_diameter_mm)],
    ['Hub radius', mm(rotor.hub_radius_mm)],
    ['Hub recess', 'Ø ' + mm(rotor.hub_recess_diameter_mm)],
    ['Spokes', String(rotor.spoke_count)],
    ['Spoke thickness', mm(rotor.spoke_thickness_mm)],
    ['Shaft inertia / mass', rotor.inertia_per_mass_mm2.toFixed(2) + ' mm²'],
  ],
  mount: [
    ['Overall height', mm(mount.height_mm)],
    ['Width', mm(mount.width_mm)],
    ['Depth', mm(mount.depth_mm)],
    ['Shaft bore', 'Ø ' + mm(mount.shaft_diameter_mm)],
    ['Bearing seat', 'Ø ' + mm(mount.bearing_seat_diameter_mm)],
    ['Mounting holes', mount.mounting_hole_count + ' × Ø ' + mm(mount.mounting_hole_diameter_mm)],
    ['Mounting pitch', pitch(mount.mounting_pitch_yz_mm)],
    ['Sensor holes', mount.sensor_hole_count + ' × Ø ' + mm(mount.sensor_hole_diameter_mm)],
    ['Sensor pitch', pitch(mount.sensor_pitch_yz_mm)],
    ['Motion', 'Stationary'],
  ],
}

export default function GeometryDialog({ sim, connected, onDismiss }: {
  sim: ReturnType<typeof useSimulation>
  connected: boolean
  onDismiss: () => void
}) {
  const ref = useRef<HTMLDialogElement>(null)
  const [part, setPart] = useState<Part>('arm')
  const [busy, setBusy] = useState(false)
  const [error, setError] = useState('')
  const p = sim.params?.simulation
  const tuning = sim.tuningProgress?.status === 'running'
  const applied = !!p && matchesPrint(p)
  useEffect(() => { ref.current?.showModal() }, [])
  const data = partData[part]
  const rows = [...details[part], ['Solid volume', data.volume_cm3.toFixed(2) + ' cm³'],
    ['Surface area', data.surface_cm2.toFixed(2) + ' cm²']]
  async function apply() {
    setBusy(true)
    try {
      await sim.applyPrintedGeometry()
      onDismiss()
    } catch (e) {
      setError(String(e))
      setBusy(false)
    }
  }
  return <dialog className="geometry" ref={ref} aria-labelledby="geometry-heading" onClose={onDismiss}
    onClick={e => { if (e.target === e.currentTarget && !busy) onDismiss() }}>
    <article>
      <header className="row-title"><h2 id="geometry-heading"><Ruler size={20}/>STL measurements</h2>
        <button className="icon-btn" aria-label="Close measurements" onClick={onDismiss}><X size={19}/></button>
      </header>
      <div className="geometry-content">
        <section>
          <div className="inspector-tabs" aria-label="Printed part">
            {(['arm', 'rotor', 'mount'] as const).map(id => <button key={id}
              aria-pressed={id === part} onClick={() => setPart(id)}>{parts[id].name}</button>)}
          </div>
          <div className="source-file">{data.file}<span>{data.triangles.toLocaleString('en-US')} triangles</span></div>
          <dl>{rows.map(([title, value]) => <div key={title}><dt>{title}</dt><dd>{value}</dd></div>)}</dl>
        </section>
        <section className="mapping">
          <h3>Simulation parameters</h3>
          <p>Arm length runs from the pivot to the motor axis. The full beam extends beyond both axes.</p>
          {p && <table><thead><tr><th>Length</th><th>Current</th><th>STL</th></tr></thead>
            <tbody>{[
              ['Arm', p.pendulum_length, arm.pivot_spacing_mm],
              ['Arm center', p.pendulum_com_length ?? p.pendulum_length / 2, arm.com_from_pivot_mm],
              ['Outer radius', p.wheel_outer_radius, rotor.outer_radius_mm],
              ['Inner radius', p.wheel_inner_radius, rotor.rim_inner_radius_mm],
            ].map(([label, current, measured]) => <tr key={label}>
              <th>{label}</th><td>{mm(Number(current) * 1000)}</td><td>{mm(Number(measured))}</td>
            </tr>)}</tbody></table>}
          <h3>Mass and inertia</h3>
          <p>Applying the STL data keeps your masses and replaces the arm center of mass and both inertias with uniform-solid estimates. These exclude the fixed mount and attached hardware.</p>
          <p>Enter the measured masses in Physics later. The inertia estimates will update with them.</p>
          {connected && <p role="alert">Disconnect hardware to change the simulation.</p>}
          {tuning && <p role="alert">Stop tuning before changing the geometry.</p>}
          {error && <p role="alert">{error}</p>}
        </section>
      </div>
      <footer>
        {(['csv', 'json'] as const).map(type => <button key={type} className="button" onClick={() => exportGeometry(type)}>
          <Download size={15}/>{type.toUpperCase()}</button>)}
        {applied ? <span><Check size={16}/>STL geometry applied</span> :
          <button className="button primary" disabled={!p || busy || connected || tuning} onClick={apply}>
            {busy ? 'Applying…' : 'Apply to simulation & reset'}</button>}
      </footer>
    </article>
  </dialog>
}
