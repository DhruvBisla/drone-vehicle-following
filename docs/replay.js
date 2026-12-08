import * as THREE from './vendor/three/three.module.js';
import { OrbitControls } from './vendor/three/OrbitControls.js';

const BLUE = 0x35647c, RUST = 0x985c40;
const xyz = (row) => new THREE.Vector3(row[0], row[1], row[2]);
const quaternion = (row) => new THREE.Quaternion(row[1], row[2], row[3], row[0]);

function cameraFor(data) {
  const c = data.camera, tilt = THREE.MathUtils.degToRad(c.tilt_deg);
  const hx = Math.tan(THREE.MathUtils.degToRad(c.fov_h_deg / 2));
  const hy = Math.tan(THREE.MathUtils.degToRad(c.fov_v_deg / 2));
  const camera = new THREE.PerspectiveCamera(c.fov_v_deg, hx / hy, .025, 500);
  const basis = new THREE.Matrix4().makeBasis(new THREE.Vector3(0, -1, 0),
    new THREE.Vector3(Math.sin(tilt), 0, Math.cos(tilt)),
    new THREE.Vector3(-Math.cos(tilt), 0, Math.sin(tilt)));
  return { camera, mount: new THREE.Quaternion().setFromRotationMatrix(basis), hx, hy };
}

function placeCamera(camera, mount, data, index) {
  camera.position.copy(xyz(data.drone[index]));
  camera.quaternion.copy(quaternion(data.quaternion_wxyz[index])).multiply(mount);
  camera.updateMatrixWorld(true);
}

// This checks the rendered pinhole convention independently of the JSON flags.
export function verifyProjection(data) {
  const { camera, mount, hx, hy } = cameraFor(data);
  let error = 0;
  data.drone.forEach((_, index) => {
    placeCamera(camera, mount, data, index);
    const local = camera.worldToLocal(xyz(data.car[index]));
    const depth = -local.z;
    const ndc = xyz(data.car[index]).project(camera);
    const uv = [ndc.x * hx, -ndc.y * hy];
    error = Math.max(error, Math.abs(depth - data.optical_depth[index]),
      ...uv.map((value, axis) => Math.abs(value - data.image_uv[index][axis])));
  });
  if (!Number.isFinite(error) || error > 1e-10) {
    throw new Error('Camera projection does not match the archived trajectory.');
  }
  return error;
}

// MJCF geometry has a body-local pose; size conventions differ from Three.js.
export function meshFromMuJoCo(geom) {
  const [x, y, z] = geom.size;
  let geometry;
  if (geom.type === 'box') geometry = new THREE.BoxGeometry(2 * x, 2 * y, 2 * z);
  else if (geom.type === 'plane') geometry = new THREE.PlaneGeometry(2 * x, 2 * y);
  else if (geom.type === 'cylinder') {
    geometry = new THREE.CylinderGeometry(x, x, 2 * y, 24);
    geometry.rotateX(Math.PI / 2); // Both native cylinders and capsules use +Z.
  } else if (geom.type === 'capsule') {
    geometry = new THREE.CapsuleGeometry(x, 2 * y, 8, 24);
    geometry.rotateX(Math.PI / 2); // Three.js +Y -> MuJoCo capsule's +Z axis.
  } else throw new Error(`Unsupported MuJoCo geometry: ${geom.type}`);
  const [r, g, b, a] = geom.rgba;
  const material = new THREE.MeshStandardMaterial({
    color: new THREE.Color().setRGB(r, g, b), roughness: .85,
    opacity: a, transparent: a < 1
  });
  const object = new THREE.Mesh(geometry, material);
  object.name = geom.name;
  object.position.copy(xyz(geom.position));
  object.quaternion.copy(quaternion(geom.quaternion_wxyz));
  return object;
}

function line(points, color, dashed = false, opacity = 1) {
  const material = dashed
    ? new THREE.LineDashedMaterial({ color, dashSize: .35, gapSize: .23, transparent: true, opacity })
    : new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity });
  const object = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), material);
  if (dashed) object.computeLineDistances();
  return object;
}

function createScene(data, model) {
  if (model.schema_version !== 1 || model.kind !== 'compiled MuJoCo scene geometry') {
    throw new Error('Unknown MuJoCo scene export.');
  }
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xf3f4f2);
  // Browser lighting differs from the native renderer; geometry and RGBA come
  // directly from the shared MuJoCo replay scene, including decorative geometry.
  scene.add(new THREE.HemisphereLight(0xffffff, 0xb3b5b1, 2.3));
  const sun = new THREE.DirectionalLight(0xffffff, 2.5);
  sun.position.set(0, 0, 20);
  scene.add(sun);
  const bodies = new Map();
  for (const body of model.bodies) {
    if (body.name !== 'world' && body.parent !== 'world') {
      throw new Error('Replay expects world-attached bodies.');
    }
    const group = new THREE.Group();
    group.name = body.name;
    group.position.copy(xyz(body.position));
    group.quaternion.copy(quaternion(body.quaternion_wxyz));
    for (const geom of body.geometries) group.add(meshFromMuJoCo(geom));
    bodies.set(body.name, group);
    scene.add(group);
  }
  const car = bodies.get('car'), drone = bodies.get('drone');
  if (!car || !drone || !bodies.has('world')) throw new Error('Incomplete MuJoCo scene.');
  const droneTrail = line(data.drone.map(xyz), BLUE, false, .72);
  const carTrail = line(data.car.map((row) => new THREE.Vector3(row[0], row[1], .035)), RUST, false, .75);
  const predictionGroup = new THREE.Group();
  const dronePrediction = line(data.drone_predictions[0].map(xyz), BLUE, true);
  const carPrediction = line(data.car_predictions[0].map((row) => new THREE.Vector3(row[0], row[1], .06)), RUST, true);
  predictionGroup.add(dronePrediction, carPrediction);
  scene.add(droneTrail, carTrail, predictionGroup);
  return { scene, car, drone, droneTrail, carTrail, predictionGroup, dronePrediction, carPrediction };
}

function frustumFor(hx, hy) {
  const far = 8, origin = new THREE.Vector3(), corners = [];
  for (const [x, y] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) {
    corners.push(new THREE.Vector3(x * hx * far, y * hy * far, -far));
  }
  const segments = [];
  corners.forEach((corner, i) => segments.push(origin, corner, corner, corners[(i + 1) % 4]));
  return new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(segments),
    new THREE.LineBasicMaterial({ color: BLUE, transparent: true, opacity: .3 }));
}

function replacePoints(object, points) {
  const attribute = object.geometry.getAttribute('position');
  points.forEach((point, index) => attribute.setXYZ(index, ...point));
  attribute.needsUpdate = true;
  object.geometry.computeBoundingSphere();
  object.computeLineDistances();
}

export async function initialize(root, { preserveDrawingBuffer = false } = {}) {
  root.classList.add('replay');
  root.innerHTML = '<p class="replay-loading" role="status">Loading the recorded 3D trajectory…</p>';
  let renderers = [];
  try {
    const [response, sceneResponse] = await Promise.all([
      fetch('assets/replay-data.json'), fetch('assets/mujoco-scene.json')
    ]);
    if (!response.ok || !sceneResponse.ok) throw new Error('Recorded trajectory or MuJoCo scene is unavailable.');
    const [data, sceneModel] = await Promise.all([response.json(), sceneResponse.json()]);
    if (data.schema_version !== 1 || data.kind !== 'recorded-pose replay') throw new Error('Unknown replay format.');
    const projectionError = verifyProjection(data);
    root.innerHTML = `
      <p class="replay-run"></p>
      <div class="replay-views">
        <div class="replay-main"><div class="replay-view-title">World view <span>drag to orbit · scroll to zoom</span></div>
          <div class="replay-world-stage"><canvas aria-label="Interactive 3D view of the recorded drone and car" tabindex="0"></canvas>
            <span class="replay-object-label replay-drone-label">Drone</span><span class="replay-object-label replay-car-label">Car</span></div></div>
        <div class="replay-side"><div class="replay-view-title">Rigid camera <span data-camera-fov></span></div>
          <div class="replay-camera-stage"><canvas aria-label="Synchronized geometric view from the rigidly mounted camera"></canvas>
            <span class="replay-crosshair" aria-hidden="true"></span><span class="replay-target" aria-hidden="true"></span></div>
          <dl class="replay-metrics"><div><dt>Separation</dt><dd data-metric="distance"></dd></div>
            <div><dt>Car reference point</dt><dd data-metric="point"></dd></div>
            <div><dt>Whole car box</dt><dd data-metric="box"></dd></div></dl>
          <p class="replay-key"><span class="replay-key-drone">Drone</span><span class="replay-key-car">Car</span><span>Dashed: prediction</span></p>
        </div>
      </div>
      <div class="replay-controls"><button type="button" data-action="play" aria-pressed="false">Play</button>
        <input class="replay-time" type="range" min="0" max="${data.drone.length - 1}" value="0" step="1" aria-label="Replay time">
        <output class="replay-clock">0.0 / ${data.time_s.at(-1).toFixed(1)} s</output>
        <label class="replay-speed-label">Speed <select class="replay-speed" aria-label="Playback speed"><option value="0.5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option></select></label></div>
      <div class="replay-options"><button type="button" data-action="reset">Reset view</button><button type="button" data-action="top">Top view</button>
        <label><input type="checkbox" data-option="follow" checked> Follow</label>
        <label><input type="checkbox" data-option="predictions" checked> Predictions</label>
        <span data-sample-interval></span></div>`;
    const find = (selector) => root.querySelector(selector);
    const names = {
      camera_tracking: 'Attitude-aware MPC', camera_tracking_no_attitude: 'Yaw-only candidate',
      team_baseline: 'Team baseline', current_state_cv: 'current-state CV',
      delayed_state_cv: 'delayed-state CV', shared_ctrv: 'shared CTRV',
      perfect_lookahead: 'perfect lookahead (oracle)', team_route: 'team route',
      smooth_lane_change: 'smooth lane change'
    };
    find('.replay-run').textContent = [data.source.controller, data.source.information_mode,
      data.source.route].map((key) => names[key] || key || 'recorded route').join(' · ');
    find('[data-camera-fov]').textContent = `${data.camera.fov_h_deg}° × ${data.camera.fov_v_deg}°`;
    find('[data-sample-interval]').textContent = `Recorded samples every ${data.dt} s`;
    const mainCanvas = find('.replay-main canvas'), cameraCanvas = find('.replay-side canvas');
    const mainRenderer = new THREE.WebGLRenderer({ canvas: mainCanvas, antialias: true, preserveDrawingBuffer });
    renderers.push(mainRenderer);
    const cameraRenderer = new THREE.WebGLRenderer({ canvas: cameraCanvas, antialias: true, preserveDrawingBuffer });
    renderers.push(cameraRenderer);
    for (const renderer of renderers) {
      renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      renderer.outputColorSpace = THREE.SRGBColorSpace;
    }
    const objects = createScene(data, sceneModel), { scene, drone, car } = objects;
    const { camera: fpv, mount, hx, hy } = cameraFor(data);
    find('.replay-camera-stage').style.aspectRatio = String(hx / hy);
    const frustum = frustumFor(hx, hy);
    fpv.add(frustum);
    scene.add(fpv);
    const outside = new THREE.PerspectiveCamera(42, 1, .05, 600);
    outside.up.set(0, 0, 1);
    const controls = new OrbitControls(outside, mainCanvas);
    controls.enableDamping = true;
    controls.dampingFactor = .15;
    controls.minDistance = 3;
    controls.maxDistance = 150;
    controls.maxPolarAngle = Math.PI * .49;
    const slider = find('.replay-time'), play = find('[data-action="play"]');
    let index = 0, playing = false, elapsed = 0, lastTime = performance.now(), dirty = true;
    let visible = true;
    const midpoint = () => xyz(data.drone[index]).add(xyz(data.car[index])).multiplyScalar(.5);
    const reset = (top = false) => {
      const center = midpoint();
      controls.target.copy(center);
      outside.position.copy(center).add(top ? new THREE.Vector3(.01, -.01, 28) : new THREE.Vector3(-13, -15, 10));
      controls.update(); dirty = true;
    };
    const setPlaying = (value) => {
      playing = value; play.textContent = value ? 'Pause' : 'Play';
      play.setAttribute('aria-pressed', String(value));
      lastTime = performance.now();
    };
    function setIndex(next) {
      const previous = midpoint(); index = next;
      const delta = midpoint().sub(previous);
      if (find('[data-option="follow"]').checked) {
        outside.position.add(delta); controls.target.add(delta);
      }
      drone.position.copy(xyz(data.drone[index]));
      drone.quaternion.copy(quaternion(data.quaternion_wxyz[index]));
      car.position.copy(xyz(data.car[index])); car.rotation.z = data.car[index][6];
      placeCamera(fpv, mount, data, index);
      objects.droneTrail.geometry.setDrawRange(0, index + 1);
      objects.carTrail.geometry.setDrawRange(0, index + 1);
      objects.predictionGroup.visible = find('[data-option="predictions"]').checked && index < data.drone_predictions.length;
      if (index < data.drone_predictions.length) {
        replacePoints(objects.dronePrediction, data.drone_predictions[index]);
        replacePoints(objects.carPrediction, data.car_predictions[index].map((p) => [p[0], p[1], p[2] + .06]));
      }
      slider.value = String(index);
      slider.setAttribute('aria-valuetext', `${data.time_s[index].toFixed(1)} seconds`);
      find('.replay-clock').textContent = `${data.time_s[index].toFixed(1)} / ${data.time_s.at(-1).toFixed(1)} s`;
      find('[data-metric="distance"]').textContent = `${data.metrics.standoff_m[index].toFixed(2)} m`;
      for (const [name, value] of [['point', data.metrics.point_visible[index]], ['box', data.metrics.box_visible[index]]]) {
        const element = find(`[data-metric="${name}"]`);
        element.textContent = value ? 'In frame' : (name === 'box' ? 'Clipped' : 'Outside frame');
        element.classList.toggle('replay-outside', !value);
      }
      const target = find('.replay-target'), uv = data.image_uv[index];
      target.style.left = `${50 * (1 + uv[0] / hx)}%`;
      target.style.top = `${50 * (1 + uv[1] / hy)}%`;
      target.hidden = !data.metrics.point_visible[index];
      dirty = true;
    }
    function draw() {
      const w = mainCanvas.clientWidth, h = mainCanvas.clientHeight;
      for (const [renderer, canvas] of [[mainRenderer, mainCanvas], [cameraRenderer, cameraCanvas]]) {
        const ratio = renderer.getPixelRatio();
        if (Math.abs(canvas.width - canvas.clientWidth * ratio) > 1 || Math.abs(canvas.height - canvas.clientHeight * ratio) > 1) {
          renderer.setSize(canvas.clientWidth, canvas.clientHeight, false);
        }
      }
      outside.aspect = w / Math.max(h, 1); outside.updateProjectionMatrix();
      drone.visible = true; frustum.visible = true;
      objects.droneTrail.visible = objects.carTrail.visible = true;
      const showPredictions = objects.predictionGroup.visible;
      mainRenderer.render(scene, outside);
      for (const [object, selector] of [[drone, '.replay-drone-label'], [car, '.replay-car-label']]) {
        const point = object.position.clone().add(new THREE.Vector3(0, 0, object === car ? 1.7 : .35)).project(outside);
        const label = find(selector);
        label.hidden = point.z < -1 || point.z > 1 || Math.abs(point.x) > 1 || Math.abs(point.y) > 1;
        label.style.left = `${(point.x + 1) * w / 2}px`; label.style.top = `${(1 - point.y) * h / 2}px`;
      }
      drone.visible = false; frustum.visible = false;
      objects.droneTrail.visible = objects.carTrail.visible = objects.predictionGroup.visible = false;
      cameraRenderer.render(scene, fpv);
      drone.visible = true; frustum.visible = true;
      objects.droneTrail.visible = objects.carTrail.visible = true;
      objects.predictionGroup.visible = showPredictions;
      dirty = false;
    }
    controls.addEventListener('change', () => { dirty = true; });
    play.addEventListener('click', () => {
      if (index === data.drone.length - 1) { elapsed = 0; setIndex(0); }
      setPlaying(!playing);
    });
    slider.addEventListener('input', () => { setPlaying(false); elapsed = Number(slider.value) * data.dt; setIndex(Number(slider.value)); });
    find('[data-action="reset"]').addEventListener('click', () => reset());
    find('[data-action="top"]').addEventListener('click', () => reset(true));
    find('[data-option="predictions"]').addEventListener('change', () => setIndex(index));
    new ResizeObserver(() => { dirty = true; }).observe(root);
    new IntersectionObserver(([entry]) => { visible = entry.isIntersecting; dirty = true; }).observe(root);
    for (const canvas of [mainCanvas, cameraCanvas]) canvas.addEventListener('webglcontextlost', (event) => {
      event.preventDefault(); setPlaying(false); root.dataset.ready = 'false';
      const fallback = document.getElementById(root.dataset.fallbackId || '');
      if (fallback) fallback.hidden = false;
    });
    function tick(now) {
      // A queued frame's timestamp can precede the click that resumed playback.
      // Never let that first frame move elapsed time below zero.
      const dt = Math.max(0, Math.min((now - lastTime) / 1000, .1)); lastTime = now;
      if (visible && !document.hidden) {
        if (playing) {
          elapsed = Math.min(data.time_s.at(-1), elapsed + dt * Number(find('.replay-speed').value));
          const next = Math.min(data.drone.length - 1, Math.floor((elapsed + 1e-9) / data.dt));
          if (next !== index) setIndex(next);
          if (elapsed >= data.time_s.at(-1)) setPlaying(false);
        }
        controls.update(); if (dirty) draw();
      }
      requestAnimationFrame(tick);
    }
    reset(); setIndex(0); draw();
    root.dataset.ready = 'true';
    root.dataset.projectionCheck = 'passed';
    root.dataset.sceneSourceSha256 = sceneModel.source.presentation_model_sha256;
    root.dataset.physicsModelSha256 = sceneModel.source.model_sha256;
    root.dataset.sceneGeometryCount = String(sceneModel.bodies.reduce((n, body) => n + body.geometries.length, 0));
    root.dataset.projectionMaxError = String(projectionError);
    const fallback = document.getElementById(root.dataset.fallbackId || '');
    if (fallback) fallback.hidden = true;
    root.dispatchEvent(new CustomEvent('replay-ready', { bubbles: true, detail: { samples: data.drone.length, projectionError } }));
    requestAnimationFrame(tick);
  } catch (error) {
    renderers.forEach((renderer) => renderer.dispose());
    root.dataset.ready = 'false';
    root.innerHTML = '<p class="replay-loading">Interactive 3D is unavailable in this browser. The recorded animation is shown below.</p>';
    console.warn('3D replay unavailable:', error);
  }
}

if (typeof document !== 'undefined') {
  const root = document.getElementById('replay-viewer');
  if (root) initialize(root);
}
