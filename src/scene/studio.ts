import * as THREE from 'three'
import { FLOOR } from './assembly'

// A small local HDR studio for the chrome and brushed metal. Values are
// radiance in linear space, including the two vertical strip softboxes.
function studioMap() {
  const w = 256, h = 128
  const pixels = new Float32Array(w * h * 4)
  for (let y = 0; y < h; y++) {
    for (let x = 0; x < w; x++) {
      const v = y / h
      const u = x / w
      let level = v < .38 ? 0.19 : v < .54 ? 0.028 : .49
      if (v > .41 && v < .8 && (Math.abs(u - .63) < .02 || Math.abs(u - .9) < .055 || u < .05)) level = 4
      if (v > .83) level = 1.7
      pixels.set([level, level * 1.015, level * 1.04, 1], 4 * (y * w + x))
    }
  }
  const map = new THREE.DataTexture(pixels, w, h, THREE.RGBAFormat, THREE.FloatType)
  map.mapping = THREE.EquirectangularReflectionMapping
  map.needsUpdate = true
  return map
}

export function studio(renderer: THREE.WebGLRenderer, scene: THREE.Scene) {
  const env = studioMap()
  scene.environment = env
  scene.environmentIntensity = .43
  renderer.toneMapping = THREE.NeutralToneMapping
  renderer.toneMappingExposure = .98
  scene.add(new THREE.HemisphereLight(0xeff4ff, 0xf9f6f3, .72))
  const key = new THREE.DirectionalLight(0xfffefd, 2.46)
  key.position.set(295, 510, 330)
  key.castShadow = true
  key.shadow.mapSize.set(512, 512)
  Object.assign(key.shadow.camera, { near: 80, far: 1300, left: -315, right: 315, top: 310, bottom: -310 })
  key.shadow.camera.updateProjectionMatrix()
  key.shadow.normalBias = .44
  key.shadow.bias = -.00028
  key.shadow.radius = 4.1
  scene.add(key)
  const rim = new THREE.DirectionalLight(0xeaf0ff, .93)
  rim.position.set(-.28, .9, -1.5)
  scene.add(rim)
  renderer.shadowMap.enabled = true
  renderer.shadowMap.type = THREE.PCFShadowMap

  // The grid lies on the same ground plane as the feet, so it remains
  // registered when rotating or zooming. Fade it into a seamless white sweep.
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(6000, 6000),
    new THREE.ShaderMaterial({
      transparent: true, depthWrite: false,
      uniforms: { showGrid: { value: true }, offset: { value: 0 } },
      vertexShader: `
        varying vec3 world;
        void main() {
          vec4 pos = modelMatrix * vec4(position,1.);
          world = pos.xyz;
          gl_Position = projectionMatrix * viewMatrix * pos;
        }`,
      fragmentShader: `
        varying vec3 world;
        uniform bool showGrid;
        uniform float offset;
        float grid(vec2 p) {
          vec2 uv = abs(fract(p - 0.5) - 0.5) / max(fwidth(p),vec2(.0001));
          return 1. - smoothstep(.08,.98,min(uv.x,uv.y));
        }
        void main() {
          vec2 p = world.xz;
          vec2 q = p - vec2(0.,2.+offset);
          vec2 edge = abs(q)-vec2(84.,60.);
          float distanceToBase = max(length(max(edge,0.))-11.,0.);
          float shadow = .54 * exp(-distanceToBase*.23)+.32 * exp(-distanceToBase*.048);
          shadow += .19 * exp(-.000049*dot(q-vec2(-62.,-48.),q-vec2(-62.,-48.)));
          float fade = 1. - smoothstep(90.,650.,length(p));
          float lines = showGrid ? (.11*grid(p/40.)+.035*grid(p/200.))*fade : 0.;
          gl_FragColor = vec4(.19,.235,.29,shadow+lines);
        }`,
    }))
  floor.rotation.x = -Math.PI / 2
  floor.position.y = FLOOR
  scene.add(floor)
  return { key, floor, dispose: () => { env.dispose(); key.shadow.dispose() } }
}

export function disposeScene(object: THREE.Object3D) {
  object.traverse(o => {
    if (o instanceof THREE.Mesh) {
      o.geometry.dispose()
      o.material.dispose()
    }
  })
}
