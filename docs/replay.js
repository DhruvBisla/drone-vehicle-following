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

function mesh(geometry, color, position = [0, 0, 0]) {
  const object = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ color, roughness: .85 }));
  object.position.set(...position);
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

function createScene(data) {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xf3f4f2);
  scene.add(new THREE.HemisphereLight(0xffffff, 0xb3b5b1, 2.3));
  const sun = new THREE.DirectionalLight(0xffffff, 2.5);
  sun.position.set(-30, -25, 80);
  scene.add(sun);
  const floor = mesh(new THREE.PlaneGeometry(500, 500), 0xecefec, [35, 30, -.04]);
  scene.add(floor);
  const grid = new THREE.GridHelper(240, 120, 0xbfc6bf, 0xd6dcd6);
  grid.rotation.x = Math.PI / 2;
  grid.position.set(40, 30, -.02);
  grid.material.transparent = true;
  grid.material.opacity = .55;
  scene.add(grid);

  // Road and wheels provide visual context only; the car trajectory is scripted.
  const roadPos = [], roadIndex = [];
  const first = data.car[0], last = data.car.at(-1);
  const extended = [[first[0] - 18 * Math.cos(first[6]), first[1] - 18 * Math.sin(first[6]), ...first.slice(2)],
    ...data.car, [last[0] + 18 * Math.cos(last[6]), last[1] + 18 * Math.sin(last[6]), ...last.slice(2)]];
  extended.forEach((row, i) => {
    const dx = -3 * Math.sin(row[6]), dy = 3 * Math.cos(row[6]);
    roadPos.push(row[0] + dx, row[1] + dy, .002, row[0] - dx, row[1] - dy, .002);
    if (i) roadIndex.push(2 * i - 2, 2 * i - 1, 2 * i, 2 * i - 1, 2 * i + 1, 2 * i);
  });
  const roadGeometry = new THREE.BufferGeometry();
  roadGeometry.setAttribute('position', new THREE.Float32BufferAttribute(roadPos, 3));
  roadGeometry.setIndex(roadIndex);
  roadGeometry.computeVertexNormals();
  const road = mesh(roadGeometry, 0xcbd0cc);
  road.material.side = THREE.DoubleSide;
  scene.add(road, line(extended.map((row) => new THREE.Vector3(row[0], row[1], .012)), 0xf7f7f2, true));

  const car = new THREE.Group();
  car.add(mesh(new THREE.BoxGeometry(4, 1.64, .8), RUST, [0, 0, .65]));
  car.add(mesh(new THREE.BoxGeometry(1.8, 1.5, .6), 0x48545a, [-.3, 0, 1.2]));
  for (const x of [-1.25, 1.25]) for (const y of [-.82, .82]) {
    const wheel = mesh(new THREE.CylinderGeometry(.3, .3, .16, 20), 0x363b3d, [x, y, .3]);
    car.add(wheel);
  }
  scene.add(car);
  const drone = new THREE.Group();
  drone.add(mesh(new THREE.BoxGeometry(.4, .3, .14), BLUE));
  for (const angle of [-Math.PI / 4, Math.PI / 4]) {
    const arm = mesh(new THREE.BoxGeometry(1, .045, .045), 0x43494c);
    arm.rotation.z = angle;
    drone.add(arm);
  }
  for (const x of [-.35, .35]) for (const y of [-.35, .35]) {
    const motor = mesh(new THREE.CylinderGeometry(.045, .045, .08, 12), 0x43494c, [x, y, .02]);
    motor.rotation.x = Math.PI / 2;
    drone.add(motor);
    const rotor = mesh(new THREE.RingGeometry(.12, .145, 32), 0x565f65, [x, y, .07]);
    rotor.material.side = THREE.DoubleSide;
    drone.add(rotor);
  }
  scene.add(drone);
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
    const response = await fetch('assets/replay-data.json');
    if (!response.ok) throw new Error('Recorded trajectory is unavailable.');
    const data = await response.json();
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
    const objects = createScene(data), { scene, drone, car } = objects;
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
      const dt = Math.min((now - lastTime) / 1000, .1); lastTime = now;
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
