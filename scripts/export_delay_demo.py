"""Export audited recorded poses for the CV/CTRV browser comparison.

No simulation or optimization runs here. New files live only below the selected
output directory. The default study is the four-condition 200 ms delay study.
"""
import argparse
import base64
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np

from replay_scene import build_scene_xml, verify_physical_fields

ROOT = Path(__file__).resolve().parents[1]
ROUTES = ('smooth_lane_change', 'speed_weave')
MODES = ('current_cv', 'causal_ctrv')
TYPES = {0: 'plane', 3: 'capsule', 5: 'cylinder', 6: 'box'}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def relative(path):
    return path.resolve().relative_to(ROOT).as_posix()


def load(path):
    return json.loads(path.read_text())


def scene(car, tilt, output):
    base = ROOT / 'models/tracking_quadrotor.xml'
    xml = build_scene_xml(car, tilt, model_path=base)
    model = mujoco.MjModel.from_xml_string(xml)
    plain = mujoco.MjModel.from_xml_string(build_scene_xml(car, tilt, model_path=base, plain=True))
    error = verify_physical_fields(plain, model)
    output.write_text(xml)
    bodies = []
    for name in ('world', 'car', 'drone'):
        bid = 0 if name == 'world' else model.body(name).id
        geoms = []
        for gid in np.flatnonzero(model.geom_bodyid == bid):
            geoms.append(dict(name=mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, int(gid)),
                              type=TYPES[int(model.geom_type[gid])],
                              size=model.geom_size[gid].tolist(), position=model.geom_pos[gid].tolist(),
                              quaternion_wxyz=model.geom_quat[gid].tolist(), rgba=model.geom_rgba[gid].tolist()))
        bodies.append(dict(name=name, position=model.body_pos[bid].tolist(),
                           quaternion_wxyz=model.body_quat[bid].tolist(), geometries=geoms))
    return dict(bodies=bodies, source=dict(model=relative(base), model_sha256=digest(base),
                presentation_scene=output.name, presentation_sha256=digest(output),
                helper_sha256=digest(ROOT/'scripts/replay_scene.py'),
                unchanged_physical_fields_max_error=error))


def projection_check(a, tilt):
    # An independent matrix construction from saved wxyz quaternions, rather
    # than trusting the archived visibility flags or browser camera convention.
    c, s = np.cos(np.deg2rad(tilt)), np.sin(np.deg2rad(tilt))
    optical = np.array([[0, -1, 0], [-s, 0, -c], [c, 0, -s]])
    maximum = 0.
    for i, q in enumerate(a['quaternion_wxyz']):
        assert abs(np.linalg.norm(q)-1) < 1e-10
        matrix = np.empty(9); mujoco.mju_quat2Mat(matrix, q)
        camera = optical @ matrix.reshape(3, 3).T @ (a['car'][i, :3]-a['drone'][i, :3])
        maximum = max(maximum, abs(camera[2]-a['optical_depth'][i]),
                      float(np.max(abs(camera[:2]/camera[2]-a['image_uv'][i]))))
    assert maximum < 1e-10, maximum
    return maximum


def run_data(directory):
    summary = load(directory/'summary.json'); m = summary['results'][0]; cfg = summary['config']
    events = load(directory/'decisions.json')
    with np.load(directory/'trajectory.npz') as z:
        a = {key: z[key] for key in z.files}
    count = len(a['drone']); dt = cfg['dt']; intervals = count-1
    assert dt == .1, 'This demo displays the frozen 100 ms recorded sample grid'
    assert intervals == m['executed_steps'] and len(a['inputs']) == intervals
    assert a['drone'].shape == (count, 7) and a['car'].shape == (count, 7)
    assert a['quaternion_wxyz'].shape == (count, 4)
    for key in ('drone', 'car', 'quaternion_wxyz', 'image_uv', 'optical_depth',
                'car_corner_uv', 'car_corner_depth', 'pattern_beta_requested_rad',
                'pattern_beta_actual_rad', 'pattern_reference_position_world'):
        assert len(a[key]) == count and np.isfinite(a[key]).all(), key
    camera = dict(tilt_deg=cfg['mpc']['cam_tilt_deg'], fov_h_deg=cfg['mpc']['fov_h_deg'], fov_v_deg=cfg['mpc']['fov_v_deg'])
    error = projection_check(a, camera['tilt_deg'])
    hx = np.tan(np.deg2rad(camera['fov_h_deg']/2)); hy = np.tan(np.deg2rad(camera['fov_v_deg']/2))
    box = ((a['car_corner_depth']>0)&(abs(a['car_corner_uv'][:,:,0])<=hx)&(abs(a['car_corner_uv'][:,:,1])<=hy)).all(axis=1)
    assert abs((1-box.mean())-m['car_box_out_of_physical_fov_fraction'])<1e-12
    base_model = ROOT/'models/tracking_quadrotor.xml'
    assert digest(base_model) == summary['source_sha256']['models/tracking_quadrotor.xml']
    delay = int(m['prescribed_delay_steps']); block = max(1, delay)
    effective = summary['effective_forecast_settings']
    assert effective['publish_every_steps'] == 1 and effective['delay_steps'] == 0 and effective['drop_probability'] == 0
    assert effective.get('computation_delay_s', 0) == delay*dt
    # Check event-to-physical-time mapping. Failed candidates never become active.
    for k, origin in enumerate(a['command_origin_decision']):
        if origin < 0:
            np.testing.assert_array_equal(a['inputs'][k], np.zeros(4))
            continue
        event = events[int(origin)]
        assert event['solver']['accepted'] and event['applied_step'] <= k
        assert event['applied_step'] == event['step'] + delay
        np.testing.assert_array_equal(a['inputs'][k], event['action'])
    if delay:
        for controls in a['control_predictions']:
            for start in range(0, controls.shape[1], block):
                np.testing.assert_allclose(controls[:,start:min(start+block,controls.shape[1])],
                                           np.repeat(controls[:,start:start+1], min(block,controls.shape[1]-start),axis=1),rtol=0,atol=1e-7)
    timeline = []
    for k in range(count):
        pending = next((e for e in events if e['step'] <= k < e['ready_step']), None)
        origin = int(a['command_origin_decision'][k]) if k < intervals else None
        timeline.append(dict(active_decision=origin,
                             pending_submit_s=None if pending is None else pending['step']*dt,
                             pending_ready_s=None if pending is None else pending['ready_step']*dt,
                             input=None if k==intervals else a['inputs'][k].tolist()))
    data = dict(source=dict(archive=relative(directory/'trajectory.npz'), archive_sha256=digest(directory/'trajectory.npz'),
                           summary=relative(directory/'summary.json'), summary_sha256=digest(directory/'summary.json'),
                           decisions_sha256=digest(directory/'decisions.json')),
                completed=bool(m['completed']), termination=m.get('termination'),
                camera=camera, dt=dt, requested_duration_s=cfg['duration_s'], delay_s=delay*dt,
                time_s=(np.arange(count)*dt).tolist(), timeline=timeline,
                metrics=dict(box_visible=box.tolist(),
                             requested_bearing_deg=np.rad2deg(a['pattern_beta_requested_rad']).tolist(),
                             actual_bearing_deg=np.rad2deg(a['pattern_beta_actual_rad']).tolist(),
                             bearing_rms_deg=float(np.sqrt(np.mean(np.rad2deg(a['pattern_bearing_error_rad'])**2))),
                             box_out_fraction=float(1-box.mean())),
                checks=dict(projection_max_error=error, state_samples=count, execution_intervals=intervals,
                            command_event_mapping_passed=True, held_block_check_passed=True))
    for key in ('drone','car','quaternion_wxyz','image_uv','optical_depth','pattern_reference_position_world'):
        data[key] = a[key].tolist()
    # JSON numeric round-trip must not silently alter the recorded trajectory.
    roundtrip=json.loads(json.dumps(data,allow_nan=False))
    for key in ('drone','car','quaternion_wxyz','image_uv','optical_depth','pattern_reference_position_world'):
        np.testing.assert_array_equal(roundtrip[key],a[key])
    return data


def export(study, out):
    audit=load(study/'audit.json')
    assert audit['passed_data_integrity'] and not audit['errors'] and audit['recorded']==4
    out.mkdir(parents=True,exist_ok=True)
    routes=[]
    for route in ROUTES:
        runs={mode:run_data(study/route/mode) for mode in MODES}
        shared=min(len(r['car']) for r in runs.values())
        np.testing.assert_array_equal(runs['current_cv']['car'][:shared],runs['causal_ctrv']['car'][:shared])
        longest=max(runs.values(),key=lambda r:len(r['car']))
        model=scene(np.array(longest['car']),longest['camera']['tilt_deg'],out/(route+'.xml'))
        routes.append(dict(id=route, scene=model, runs=runs))
    data=dict(schema_version=1,kind='audited recorded CV/CTRV comparison',
              study=relative(study),audit_sha256=digest(study/'audit.json'),
              protocol_sha256=digest(study/'protocol.json'),routes=routes,
              scope='Recorded 100 ms poses; no browser physics or optimization. Prescribed compute delay is separate from measured solve runtime. Exact state communication, no loss/noise. Geometric FOV excludes occlusion. Scene decorations do not change physics.')
    (out/'comparison.json').write_text(json.dumps(data,separators=(',',':'),allow_nan=False)+'\n')
    offline(out, data)
    print(json.dumps(dict(output=relative(out/'comparison.json'),study=data['study'],
                          runs=[dict(route=r['id'],mode=m,**d['checks']) for r in routes for m,d in r['runs'].items()]),indent=2))


def offline(out, data):
    """Optional user-openable artifact; embeds local modules/data, no server fetch.

    This is not used to bypass browser-tool local-file restrictions. It is a
    standalone deliverable for the user and still requires browser QA.
    """
    docs=ROOT/'docs'
    uri=lambda text:'data:text/javascript;base64,'+base64.b64encode(text.encode()).decode()
    core=(docs/'vendor/three/three.core.js').read_text()
    three=(docs/'vendor/three/three.module.js').read_text().replace("'./three.core.js'", "'three-core'")
    orbit=(docs/'vendor/three/OrbitControls.js').read_text()
    helper=(docs/'replay.js').read_text().replace("'./vendor/three/three.module.js'", "'three'").replace("'./vendor/three/OrbitControls.js'", "'orbit'")
    imports=json.dumps(dict(imports={'three-core':uri(core),'three':uri(three),'orbit':uri(orbit),'replay-helper':uri(helper)}),separators=(',',':'))
    script=(docs/'delay-demo.js').read_text().replace("'./vendor/three/three.module.js'", "'three'").replace("'./vendor/three/OrbitControls.js'", "'orbit'").replace("'./replay.js'", "'replay-helper'")
    script=script.replace("await fetch('assets/delay-demo/comparison.json')", "({ok:true,json:async()=>JSON.parse(document.getElementById('archived-data').textContent)})")
    script+="\nconst dataLink=document.querySelector('nav a:last-child');dataLink.href=URL.createObjectURL(new Blob([document.getElementById('archived-data').textContent],{type:'application/json'}));dataLink.download='comparison.json';\n"
    html=(docs/'delay-demo.html').read_text()
    html=html.replace('<link rel="stylesheet" href="delay-demo.css">','<style>'+(docs/'delay-demo.css').read_text()+'</style>')
    html=html.replace('<script type="importmap">{"imports":{"three":"./vendor/three/three.module.js"}}</script>', '<script type="importmap">'+imports+'</script>')
    html=html.replace('<script type="module" src="delay-demo.js"></script>', '<script type="module">'+script.replace('</script','<\\/script')+'</script>')
    html=html.replace('<body>','<body><script type="application/json" id="archived-data">'+json.dumps(data,separators=(',',':'),allow_nan=False).replace('<','\\u003c')+'</script>')
    html=html.replace('href="index.html"','href="https://yuc-0423.github.io/drone-vehicle-following-site/"')
    html=html.replace('href="assets/delay-demo/comparison.json"','href="comparison.json"')
    (out/'offline.html').write_text(html)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--study',type=Path,default=ROOT/'results/forecast-delay-20261208')
    p.add_argument('--output',type=Path,default=ROOT/'docs/assets/delay-demo')
    args=p.parse_args(); export(args.study.resolve(),args.output.resolve())
