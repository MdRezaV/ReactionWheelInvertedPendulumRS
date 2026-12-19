"""Measure the original watertight Rhino solids, before rendering simplification.

Usage: python scripts/measure-stl.py "/path/to/STL FILES"
Requires trimesh, numpy, scipy. The project STL coordinates are in millimetres.
"""
import csv
import json
import sys
from pathlib import Path

import numpy as np
import trimesh

root = Path(__file__).resolve().parents[1]
parts = {}
paths = {}


def load(key, filename):
    m = trimesh.load_mesh(Path(sys.argv[1]) / filename)
    if not m.is_volume:
        raise ValueError(f"{filename} must be a closed oriented volume")
    x, y, z = m.extents
    parts[key] = dict(file=filename, triangles=len(m.faces), height_mm=z, width_mm=y,
                      depth_mm=x, volume_cm3=m.volume/1000, surface_cm2=m.area/100,
                      centroid_xyz_mm=m.center_mass.tolist(),
                      centroid_inertia_per_mass_mm2=(m.moment_inertia/m.volume).tolist())
    return m


def section(mesh, x):
    cut = mesh.section([1, 0, 0], [x, 0, 0])
    loops = [e.discrete(cut.vertices)[:, 1:] for e in cut.entities]
    return sorted(loops, key=lambda a: -np.ptp(a, axis=0).sum())


def circle(loop):
    # Fit the bore centre in the YZ plane by least squares.
    a = np.column_stack((loop*2, np.ones(len(loop))))
    centre = np.linalg.lstsq(a, np.sum(loop*loop, axis=1), rcond=None)[0][:2]
    distance = np.linalg.norm(loop - centre, axis=1)
    if distance.std() > .001:
        raise ValueError("Selected section is not circular")
    return centre, round(float(distance.mean()), 3)


def simplify(points, tolerance=.045):
    # Ramer-Douglas-Peucker for the front-view outlines only.
    delta = points[-1] - points[0]
    offset = points - points[0]
    u = np.clip(offset @ delta / max(1e-12, delta @ delta), 0, 1)
    distance = np.linalg.norm(offset - u[:, None] * delta, axis=1)
    j = np.argmax(distance)
    if distance[j] < tolerance:
        return points[[0, -1]]
    return np.vstack([simplify(points[:j+1])[:-1], simplify(points[j:])])


def outline(loop, centre):
    xy = simplify(loop-centre)
    return 'M' + 'L'.join(f'{x:.2f},{y:.2f}' for x, y in xy) + 'Z'


arm = load('arm', 'paye 2.stl')
rotor = load('rotor', 'ring.stl')
mount = load('mount', 'link sensor.stl')
beam, motor, bearing = section(arm, -54)
pivot, pivot_r = circle(bearing)
motor_center, motor_r = circle(motor)
pin, pin_r = circle(section(arm, -82)[0])
length = np.linalg.norm(motor_center - pivot)
centre_offset = arm.center_mass[1:] - pivot
parts['arm'].update(
    pivot_spacing_mm=length, pivot_bore_diameter_mm=2*pivot_r,
    motor_bore_diameter_mm=2*motor_r, beam_thickness_mm=np.ptp(arm.bounds[:, 0]) -
    (arm.vertices[arm.vertices[:,2] < -45, 0].min() - arm.bounds[0,0]),
    pivot_to_top_mm=pivot[1]-arm.bounds[0,2], pivot_to_bottom_mm=arm.bounds[1,2]-pivot[1],
    pin_spacing_mm=np.linalg.norm(pin-pivot), pin_diameter_mm=2*pin_r,
    pivot_yz_mm=pivot.tolist(), motor_yz_mm=motor_center.tolist(),
    com_from_pivot_mm=np.linalg.norm(centre_offset),
    inertia_per_mass_mm2=arm.moment_inertia[0,0]/arm.volume + centre_offset @ centre_offset,
)
paths['arm'] = outline(beam, pivot)

outer, inner, hub, shaft = section(rotor, -85)
axis, outer_r = circle(outer)
inner_r, hub_r, shaft_r = (circle(p)[1] for p in (inner, hub, shaft))
pockets = section(rotor, -71)[1:-1]
paths['pockets'] = ''.join(outline(p, axis) for p in pockets)
spoke = rotor.vertices[np.abs(np.linalg.norm(rotor.vertices[:,1:] - axis, axis=1)-40) < 2]
parts['rotor'].update(
    outer_radius_mm=outer_r, rim_inner_radius_mm=inner_r, rim_width_mm=outer_r-inner_r,
    hub_radius_mm=hub_r, shaft_diameter_mm=2*shaft_r,
    hub_recess_diameter_mm=circle(section(rotor, -77)[-1])[1]*2,
    spoke_count=len(pockets), spoke_thickness_mm=np.ptp(spoke[:,0]),
    inertia_per_mass_mm2=rotor.moment_inertia[0,0]/rotor.volume,
    axis_yz_mm=axis.tolist(),
)
mount_axis, sensor_r = circle(section(mount, -15)[-1])
holes = [circle(p) for p in section(mount,15)[1:]]
screws = [circle(p) for p in section(mount,46)[2:]]
parts['mount'].update(
    shaft_diameter_mm=sensor_r*2, bearing_seat_diameter_mm=circle(section(mount,-23)[-1])[1]*2,
    mounting_hole_count=len(holes), mounting_hole_diameter_mm=holes[0][1]*2,
    mounting_pitch_yz_mm=np.ptp([p[0] for p in holes],axis=0).tolist(),
    sensor_hole_count=len(screws), sensor_hole_diameter_mm=screws[0][1]*2,
    sensor_pitch_yz_mm=np.ptp([p[0] for p in screws],axis=0).tolist(),
    axis_yz_mm=mount_axis.tolist(),
)
assert len(pockets) == 5 and len(holes) == len(screws) == 4
assert np.linalg.norm(pivot-mount_axis) < .001


def rounded(value):
    if isinstance(value, dict):
        return {k:rounded(v) for k,v in value.items()}
    if isinstance(value, list):
        return [rounded(e) for e in value]
    return round(float(value), 8) if isinstance(value, (float, np.floating)) else value


parts = rounded(parts)
# SI values used directly in the solver. No assumed mass enters this export.
a, w = parts['arm'], parts['rotor']
simulation_si = dict(
    pendulum_length_m=round(a['pivot_spacing_mm'] / 1000, 11),
    pendulum_com_length_m=round(a['com_from_pivot_mm'] / 1000, 11),
    pendulum_inertia_per_mass_m2=round(a['inertia_per_mass_mm2'] / 1e6, 14),
    wheel_outer_radius_m=w['outer_radius_mm'] / 1000,
    wheel_inner_radius_m=w['rim_inner_radius_mm'] / 1000,
    wheel_inertia_per_mass_m2=round(w['inertia_per_mass_mm2'] / 1e6, 14),
)
report = dict(
    simulation_si=simulation_si,
    units="Simulation in m and m². Parts in mm, cm² and cm³. Original Rhino XYZ basis. Revolute axes parallel to X.",
    assumptions="Uniform solids. Masses not measured. Mount stationary. Hardware excluded. Arm inertia about pivot, wheel inertia about shaft. Multiply mm² by mass in kg and 1e-6 to get kg·m².",
    parts=parts,
)
out = root/'measurements'
out.mkdir(exist_ok=True)
(out/'printed-parts.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
with (out/'printed-parts.csv').open('w', newline='') as f:
    writer = csv.writer(f)
    writer.writerow(['file','property','value'])
    for key, value in simulation_si.items():
        writer.writerow(['simulation_si', key, value])
    for part in parts.values():
        for key,val in part.items():
            if key != 'file':
                writer.writerow([part['file'],key,json.dumps(val)])
(root/'src/model/profiles.json').write_text(json.dumps(paths,indent=2)+'\n')
