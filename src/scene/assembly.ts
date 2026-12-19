import * as THREE from 'three'
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js'
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'

// World units are millimetres. Keep the printed geometry independent from the
// lumped mass parameters of the solver. All revolute joints rotate about +Z.
import { ARM_LENGTH, partIds, type Part } from '../model/geometry'
export const FLOOR = -249

const material = (color: number, metalness: number, roughness: number) =>
  new THREE.MeshStandardMaterial({ color, metalness, roughness })

function group(parent: THREE.Object3D, x = 0, y = 0, z = 0) {
  const result = new THREE.Group()
  result.position.set(x, y, z)
  parent.add(result)
  return result
}

function shape(parent: THREE.Object3D, geometry: THREE.BufferGeometry, mat: THREE.Material,
  x: number, y: number, z: number) {
  const mesh = new THREE.Mesh(geometry, mat)
  mesh.castShadow = mesh.receiveShadow = true
  mesh.position.set(x, y, z)
  parent.add(mesh)
  return mesh
}

function box(parent: THREE.Object3D, mat: THREE.Material, x: number, y: number, z: number,
  width: number, height: number, depth: number, bevel = 0) {
  return shape(parent, bevel ? new RoundedBoxGeometry(width, height, depth, 3, bevel)
    : new THREE.BoxGeometry(width, height, depth), mat, x, y, z)
}

function cylinder(parent: THREE.Object3D, mat: THREE.Material, x: number, y: number, z: number,
  radius: number, depth: number, sides = 48) {
  const geo = new THREE.CylinderGeometry(radius, radius, depth, sides)
  geo.rotateX(Math.PI / 2)
  return shape(parent, geo, mat, x, y, z)
}

function rim(parent: THREE.Object3D, mat: THREE.Material, x: number, y: number, z: number,
  radius: number, thickness: number) {
  return shape(parent, new THREE.TorusGeometry(radius, thickness, 8, 64), mat, x, y, z)
}

function plate(parent: THREE.Object3D, mat: THREE.Material, y: number,
  w: number, d: number, h: number, radius: number, edge: number) {
  const outline = new THREE.Shape()
  const a = w / 2 - radius
  const b = d / 2 - radius
  outline.absarc(a, b, radius, 0, Math.PI / 2)
  outline.absarc(-a, b, radius, Math.PI / 2, Math.PI)
  outline.absarc(-a, -b, radius, Math.PI, 1.5 * Math.PI)
  outline.absarc(a, -b, radius, 1.5 * Math.PI, 2 * Math.PI)
  const geo = new THREE.ExtrudeGeometry(outline, { depth: h - edge * 2, bevelSegments: 5,
    bevelSize: edge, bevelThickness: edge, curveSegments: 10 })
  geo.center().rotateX(-Math.PI / 2)
  return shape(parent, geo, mat, 0, y, 0)
}

// Local contact shadows around the foot of the column, screw recesses,
// and collar. These broad occlusions are separate from the key light.
function coatedAluminum() {
  const mat = material(0xfafafa, .06, .42)
  mat.onBeforeCompile = shader => {
    shader.vertexShader = 'varying vec3 fixture;\n' + shader.vertexShader.replace(
      '#include <begin_vertex>', '#include <begin_vertex>\n fixture = position;')
    shader.fragmentShader = 'varying vec3 fixture;\n' + shader.fragmentShader.replace(
      '#include <color_fragment>', `
      #include <color_fragment>
      vec2 p = abs(fixture.xz);
      float ao = 0.;
      if (abs(fixture.y - 7.) < .001) {
        vec2 base = vec2(p.x, abs(fixture.z + 40.));
        float corner = max(0., length(max(vec2(0.),base-vec2(36.,23.)))-6.);
        ao = .45*exp(-corner*.39)+.19*exp(-corner*.035);
        ao += .64*exp(-max(0.,length(p-vec2(80.,56.))-4.)*.52);
      }
      float collar = max(0.,abs(fixture.y)-73.);
      ao += smoothstep(25.,94.,abs(fixture.y))*.18 + min(.31,.0009*collar*collar);
      diffuseColor.rgb *= 1.-min(ao,.84);
      `)
  }
  return mat
}

function printedPlastic() {
  const pla = material(0xfafaf9, 0.02, 0.57)
  pla.vertexColors = true
  const mounted = { value: true }
  pla.userData.mounted = mounted
  // Print strata fade below pixel resolution. Use local space to lock the
  // texture to each part while the arm and rotor turn independently.
  pla.onBeforeCompile = shader => {
    shader.uniforms.mounted = mounted
    shader.vertexShader = 'varying vec3 printPos;\n' + shader.vertexShader.replace(
      '#include <begin_vertex>', '#include <begin_vertex>\n printPos = position;')
    shader.fragmentShader = 'uniform bool mounted; varying vec3 printPos;\n' + shader.fragmentShader.replace(
      '#include <color_fragment>', `
      #include <color_fragment>
      float level = printPos.z * 4.0;
      // Occlusion at the counterweight, the motor seat and the pivot.
      if (mounted && printPos.z > 41. && printPos.z < 65.5) {
        float pin = max(length(printPos.xy - vec2(0.,-74.31))-14., 0.);
        float axle = max(length(printPos.xy)-10., 0.);
        float motor = max(length(printPos.xy - vec2(0.,130.186))-28., 0.);
        diffuseColor.rgb *= 1. - .4*exp(-pin*.27) - .36*exp(-axle*.25) - .26*exp(-motor*.06);
      }
      if (mounted && printPos.z > 9.9 && printPos.z < 10.1) {
        diffuseColor.rgb *= 1. - .43*exp(-max(length(printPos.xy)-8.5,0.)*.6);
      }
      float attenuation = 1.0 - smoothstep(.18, .8, fwidth(level));
      diffuseColor.rgb *= 1.0 - .041 * cos(6.283185 * level) * attenuation;
      `)
  }
  return pla
}

const cache = new Map<Part, Promise<THREE.BufferGeometry>>()
function geometry(id: Part) {
  if (!cache.has(id)) {
    const loader = new GLTFLoader()
    cache.set(id, loader.loadAsync('/models/' + id + '.glb').then(gltf => {
      const mesh = gltf.scene.children[0] as THREE.Mesh
      return mesh.geometry
    }).catch(error => {
      cache.delete(id)
      throw error
    }))
  }
  return cache.get(id)!
}

// Batch the rigid hardware by material. Keep the three printed parts and
// locally shaded machined pieces independent for isolation and animation.
function batchHardware(parent: THREE.Group, materials: THREE.Material[]) {
  const batches = new Map(materials.map(mat => [mat, [] as THREE.Mesh[]]))
  parent.updateWorldMatrix(true, true)
  const inverse = parent.matrixWorld.clone().invert()
  parent.traverse(node => {
    if (node instanceof THREE.Mesh) batches.get(node.material)?.push(node)
  })
  for (const [mat, meshes] of batches) {
    if (meshes.length < 2) continue
    const buffers = meshes.map(mesh => {
      const geometry = mesh.geometry
      geometry.applyMatrix4(new THREE.Matrix4().multiplyMatrices(inverse, mesh.matrixWorld))
      mesh.removeFromParent()
      return geometry.index ? geometry : geometry.setIndex(Array.from({ length: geometry.attributes.position.count }, (_, i) => i))
    })
    const merged = mergeGeometries(buffers)
    shape(parent, merged, mat, 0, 0, 0)
  }
}

export async function makeAssembly() {
  const [wheelGeo, armGeo, sensorGeo] = await Promise.all(partIds.map(geometry))
  const root = new THREE.Group()
  const whites = printedPlastic()
  const enamel = coatedAluminum()
  const aluminum = material(0xc9cdd2, 0.77, 0.31)
  const steel = material(0xd2d5da, 0.94, 0.19)
  const graphite = material(0x44484e, 0.68, 0.33)
  const rubber = material(0x212327, 0.07, 0.74)
  const seam = material(0x777e84, 0.65, 0.47)
  const stand = group(root)
  const mount = group(root)
  const arm = group(root)
  const rotor = group(arm, 0, ARM_LENGTH, 77.065)
  const prints = {
    mount: shape(mount, sensorGeo.clone(), whites, 0, 0, 0),
    arm: shape(arm, armGeo.clone(), whites, 0, 0, 0),
    rotor: shape(rotor, wheelGeo.clone(), whites, 0, 0, 0),
  }
  for (const id of partIds) prints[id].name = id

  function screw(parent: THREE.Object3D, x: number, y: number, z: number, scale = 1, top = false) {
    const head = group(parent, x, y, z)
    if (top) head.rotation.x = -Math.PI / 2
    head.scale.setScalar(scale)
    cylinder(head, seam, 0, 0, 0, 4.45, .6)
    cylinder(head, aluminum, 0, 0, .38, 4.1, .6)
    cylinder(head, graphite, 0, 0, 1.1, 3.15, 1.65)
    rim(head, steel, 0, 0, 1.89, 2.92, .21)
    cylinder(head, steel, 0, 0, 2, 2.77, .22)
    cylinder(head, rubber, 0, 0, 2.14, 1.7, .14, 6)
  }

  // Illustrative benchtop fixture. Its rear column clears the swept wheel.
  const base = group(stand, 0, FLOOR, 2)
  plate(base, seam, 5, 194, 146, 3, 12, .55)
  plate(base, enamel, 12.5, 197, 149, 14, 13, 1.5)
  for (const x of [-80, 80]) {
    for (const z of [-56, 56]) {
      cylinder(base, rubber, x, 2.5, z, 10, 5).rotation.x = Math.PI / 2
      screw(base, x, 19.5, z, 1.19, true)
    }
  }
  const upright = group(base, 0, 19.5, -40)
  plate(upright, seam, .7, 86, 59, 1.4, 6, .35)
  plate(upright, enamel, 5.3, 84, 58, 8, 6, 1)
  for (const x of [-32, 32]) {
    for (const z of [-18, 18]) screw(upright, x, 9.5, z, 1, true)
  }
  box(upright, enamel, 0, 107, 0, 44.4, 197, 36, 2)
  for (const side of [-1, 1]) {
    box(upright, seam, side * 22.2, 106, 0, .16, 192, 3)
    box(upright, aluminum, side * 22.3, 106, 0, .2, 192, 1.7)
    box(upright, aluminum, side * 16.7, 107, 18, 1.3, 192, .12)
  }
  box(upright, enamel, 0, 14.5, 0, 47, 11, 39, 1.8)
  for (const x of [-10.8, 10.8]) {
    for (const y of [-38.3, -63.8]) {
      const z = 27 - (Math.abs(y) - 24) * .862
      cylinder(mount, graphite, x, y, (z - 22) / 2, 3.4, z + 18)
      screw(mount, x, y, z - 3.5, 1.03)
    }
  }

  // Bearing, encoder, pivot pin, collars and retaining screw.
  cylinder(mount, graphite, 0, 0, 22.9, 15, 9)
  cylinder(mount, aluminum, 0, 0, 27.1, 14, 1.1)
  cylinder(mount, rubber, 0, 0, 27.75, 12.3, .7)
  rim(mount, steel, 0, 0, 28.1, 12.9, .45)
  cylinder(mount, steel, 0, 0, 31, 8.5, 6.4)
  cylinder(mount, steel, 0, 0, -5, 5, 82)
  const encoder = group(mount, 0, 0, -47.7)
  encoder.rotation.y = Math.PI
  box(encoder, graphite, 0, 0, 0, 23, 23, 1.5, .6)
  box(encoder, rubber, 0, 0, 1.4, 6, 5, 1.4, .45)
  for (const x of [-8.15, 8.15]) {
    for (const y of [-8.15, 8.15]) screw(encoder, x, y, .8, .68)
  }
  cylinder(arm, aluminum, 0, 0, 38.3, 10.6, 9.3)
  cylinder(arm, steel, 0, 0, 51, 4.95, 34)
  cylinder(arm, seam, 0, 0, 65, 10.2, 2)
  cylinder(arm, aluminum, 0, 0, 66.6, 9.3, 1.7)
  rim(arm, steel, 0, 0, 67, 8.6, .75)
  cylinder(arm, graphite, 0, 0, 68.3, 6.3, 2.2)
  screw(arm, 0, 0, 69.6, 1.1)

  // Motor, rear end bell, leads and shaft. The rotor spins relative to the arm.
  const motor = group(arm, 0, ARM_LENGTH)
  cylinder(motor, aluminum, 0, 0, 33, 11.93, 56)
  cylinder(motor, graphite, 0, 0, 34, 12.06, 1.4)
  cylinder(motor, graphite, 0, 0, 5, 11.99, 5)
  cylinder(motor, steel, 0, 0, 61.5, 7.3, 3.4)
  cylinder(motor, graphite, 0, 0, 65, 4.8, 5)
  cylinder(motor, steel, 0, 0, 72.5, 2, 15)
  for (const x of [-1, 1]) {
    const path = new THREE.CatmullRomCurve3([
      new THREE.Vector3(x * 7, ARM_LENGTH, 3), new THREE.Vector3(x * 7, ARM_LENGTH - 6, -3),
      new THREE.Vector3(x * 4, ARM_LENGTH - 28, 33), new THREE.Vector3(x, ARM_LENGTH - 37, 43),
      new THREE.Vector3(x, 12, 43), new THREE.Vector3(x, 0, 37),
    ])
    shape(arm, new THREE.TubeGeometry(path, 36, .86, 8), x > 0 ? graphite : seam, 0, 0, 0)
  }
  cylinder(rotor, seam, 0, 0, 10.1, 8.6, .55)
  cylinder(rotor, aluminum, 0, 0, 10.8, 8, 1)
  rim(rotor, steel, 0, 0, 11, 7.55, .4)
  cylinder(rotor, graphite, 0, 0, 12.1, 5.7, 2)
  screw(rotor, 0, 0, 13, 1.05)

  // The short printed pin opposite the wheel takes a stack of trim weights.
  for (let i = 0; i < 4; i++) {
    cylinder(arm, aluminum, 0, -74.31, 63.8 + i * 5.6, 15.4, 5.3)
    rim(arm, steel, 0, -74.31, 66.18 + i * 5.6, 15.05, .34)
  }
  cylinder(arm, graphite, 0, -74.31, 85.9, 10.5, 2)
  screw(arm, 0, -74.31, 87.1, 1.35)

  // Rotor has a different rotation from the arm, so batch them separately.
  arm.remove(rotor)
  for (const group of [stand, mount, arm, rotor]) {
    batchHardware(group, [aluminum, steel, graphite, seam, rubber])
  }
  arm.add(rotor)

  function pose(theta: number, phi: number, spread: number) {
    arm.rotation.z = -theta
    rotor.rotation.z = -phi
    arm.position.z = 72 * spread
    rotor.position.z = 77.065 + 96 * spread
    mount.position.z = 14 * spread
    stand.position.z = -35 * spread
  }
  return { root, prints, rotor, arm, mount, pose, mounted: whites.userData.mounted as { value: boolean } }
}
export type Assembly = Awaited<ReturnType<typeof makeAssembly>>
