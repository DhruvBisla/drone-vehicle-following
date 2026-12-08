"""Export the compiled MuJoCo primitives used by the archived browser replay.

CPU-only model compilation; no MjData, physics steps or renderer is created.
Run from the repository root with .venv/bin/python scripts/export_browser_scene.py.
The archive/model hashes and recorded drone inertia are checked before writing.
"""

import argparse
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np

if __package__:
    from .replay_scene import build_scene_xml, verify_physical_fields
else:
    from replay_scene import build_scene_xml, verify_physical_fields


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MODEL = ROOT / 'models/tracking_quadrotor.xml'
DEFAULT_REPLAY = ROOT / 'docs/assets/replay-data.json'
GEOMETRY_TYPES = {
    int(mujoco.mjtGeom.mjGEOM_PLANE): 'plane',
    int(mujoco.mjtGeom.mjGEOM_BOX): 'box',
    int(mujoco.mjtGeom.mjGEOM_CAPSULE): 'capsule',
    int(mujoco.mjtGeom.mjGEOM_CYLINDER): 'cylinder',
}


def relative(path):
    """Public provenance must contain repository-relative paths only."""
    return path.resolve().relative_to(ROOT).as_posix()


def vector(value, size, name, quaternion=False):
    value = np.asarray(value)
    if value.shape != (size,) or not np.all(np.isfinite(value)):
        raise ValueError(f'{name}: expected a finite {size}-vector')
    if quaternion and not np.isclose(np.linalg.norm(value), 1., rtol=0, atol=1e-12):
        raise ValueError(f'{name}: quaternion is not normalized')
    return value.tolist()


def export(model_path, replay_path, summary_path, output,
           presentation_path=ROOT / 'models/replay_scene_team_route.xml'):
    output_relative = relative(output)
    replay = json.loads(replay_path.read_text())
    source = replay['source']
    if replay.get('kind') != 'recorded-pose replay' or source['plant'] != 'mujoco_rigid_body':
        raise ValueError('Expected the exported MuJoCo recorded-pose replay')
    archive = ROOT / source['run']
    archive_path = relative(archive)
    archive_hash = hashlib.sha256(archive.read_bytes()).hexdigest()
    if archive_hash != source['sha256']:
        raise ValueError('Replay archive hash does not match the website replay')
    summary_path = summary_path or archive.parent / 'summary.json'
    summary = json.loads(summary_path.read_text())
    model_relative = relative(model_path)
    model_hash = hashlib.sha256(model_path.read_bytes()).hexdigest()
    expected_hash = summary['source_sha256'][model_relative]
    if model_hash != expected_hash:
        raise ValueError('Model XML hash does not match the website replay archive')
    if summary['git_commit'] != source['revision']:
        raise ValueError('Summary revision does not match the website replay archive')
    record = next(row for row in summary['results']
                  if (row['controller'], row['plant'], row['information_mode']) ==
                  (source['controller'], source['plant'], source['information_mode']))

    presentation_relative = relative(presentation_path)
    car = np.asarray(replay['car'], dtype=float)
    tilt = replay['camera']['tilt_deg']
    xml = build_scene_xml(car, tilt, model_path=model_path)
    plain_xml = build_scene_xml(car, tilt, model_path=model_path, plain=True)
    model = mujoco.MjModel.from_xml_string(xml)
    physical_field_error = verify_physical_fields(mujoco.MjModel.from_xml_string(plain_xml), model)
    presentation_hash = hashlib.sha256(xml.encode()).hexdigest()
    helper = ROOT / 'scripts/replay_scene.py'
    drone = model.body('drone')
    recorded = record['plant_parameters_and_final_diagnostics']
    if (float(drone.mass[0]) != recorded['mass_kg'] or
            not np.array_equal(drone.inertia, recorded['inertia_kg_m2'])):
        raise ValueError('Compiled drone mass/inertia differ from archived runtime parameters')

    bodies = []
    for name in ('world', 'car', 'drone'):
        body_id = 0 if name == 'world' else model.body(name).id
        body = {
            'name': name,
            'parent': None if body_id == 0 else mujoco.mj_id2name(
                model, mujoco.mjtObj.mjOBJ_BODY, int(model.body_parentid[body_id])),
            'position': vector(model.body_pos[body_id], 3, name + ' position'),
            'quaternion_wxyz': vector(model.body_quat[body_id], 4, name + ' quaternion', True),
            'mocap': bool(model.body_mocapid[body_id] >= 0),
            'mass_kg': float(model.body_mass[body_id]),
            'principal_inertia_kg_m2': vector(model.body_inertia[body_id], 3, name + ' inertia'),
            'inertial_position': vector(model.body_ipos[body_id], 3, name + ' inertial position'),
            'inertial_quaternion_wxyz': vector(model.body_iquat[body_id], 4,
                                              name + ' inertial quaternion', True),
            'geometries': [],
        }
        for geom_id in np.flatnonzero(model.geom_bodyid == body_id):
            geom_id = int(geom_id)
            geom_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id)
            geom_type = int(model.geom_type[geom_id])
            if geom_type not in GEOMETRY_TYPES:
                raise ValueError(f'Unsupported MuJoCo geometry {geom_name}: type {geom_type}')
            if not geom_name:
                raise ValueError('Every exported geometry must have a MuJoCo name')
            body['geometries'].append({
                'name': geom_name,
                'type': GEOMETRY_TYPES[geom_type],
                'position': vector(model.geom_pos[geom_id], 3, geom_name + ' position'),
                'quaternion_wxyz': vector(model.geom_quat[geom_id], 4,
                                          geom_name + ' quaternion', True),
                'size': vector(model.geom_size[geom_id], 3, geom_name + ' size'),
                'rgba': vector(model.geom_rgba[geom_id], 4, geom_name + ' rgba'),
                'contype': int(model.geom_contype[geom_id]),
                'conaffinity': int(model.geom_conaffinity[geom_id]),
            })
        bodies.append(body)

    data = {
        'schema_version': 1,
        'kind': 'compiled MuJoCo scene geometry',
        'source': {
            'model_path': model_relative,
            'model_sha256': model_hash,
            'presentation_model_path': presentation_relative,
            'presentation_model_sha256': presentation_hash,
            'scene_helper_path': relative(helper),
            'scene_helper_sha256': hashlib.sha256(helper.read_bytes()).hexdigest(),
            'replay_archive': archive_path,
            'replay_archive_sha256': archive_hash,
            'archive_summary': relative(summary_path),
            'archive_model_sha256': expected_hash,
            'mujoco_version': mujoco.__version__,
        },
        'units': {'length': 'm', 'mass': 'kg', 'inertia': 'kg m^2'},
        'bodies': bodies,
        'semantics': {
            'geometry_poses': 'Positions and w,x,y,z quaternions are relative to the owning body.',
            'body_poses': 'Model-default local poses; recorded car/drone poses override these during playback.',
            'box_size': 'Half extents along the geometry local x,y,z axes.',
            'capsule_size': 'Radius, half length of the cylinder, unused; cylinder axis is geometry local z.',
            'cylinder_size': 'Radius, half height, unused; cylinder axis is geometry local z.',
            'plane_size': 'MuJoCo plane size parameters; first two values are rendering half extents. Collision plane is infinite.',
            'inertia': 'Principal moments in the inertial frame. Metadata only; browser playback does not integrate physics.',
            'car_mass': 'Compiled bookkeeping value for a kinematic mocap body; it does not determine car motion.',
            'scope': 'Shared native/browser presentation geometry: original scene plus a non-contact road, wheels, motors and rotor discs. No new physics or physical fidelity; lighting/rendering may differ.',
            'decorations': 'Added geoms have mass=0, contype=0 and conaffinity=0. Original compiled car/drone inertials are explicitly preserved.',
            'car_envelope': 'Presentation car, including wheels, fits the archived 4 x 1.8 x 1.5 m visibility box.',
        },
    }
    text = json.dumps(data, indent=2, allow_nan=False) + '\n'
    decoded = json.loads(text)
    for actual, round_trip in zip(data['bodies'], decoded['bodies']):
        if actual != round_trip:
            raise ValueError('Geometry float round trip failed')
    output.parent.mkdir(parents=True, exist_ok=True)
    presentation_path.parent.mkdir(parents=True, exist_ok=True)
    presentation_path.write_text(xml)
    output.write_text(text)
    print(json.dumps({'output': output_relative, 'model_sha256': model_hash,
                      'presentation_model': presentation_relative,
                      'presentation_model_sha256': presentation_hash,
                      'physical_field_max_error': physical_field_error,
                      'bodies': len(bodies),
                      'geometries': sum(len(body['geometries']) for body in bodies),
                      'validation': 'archive/model hashes, recorded mass/inertia, supported primitives, finite poses and float round trip passed',
                      'bytes': output.stat().st_size}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, default=DEFAULT_MODEL)
    parser.add_argument('--replay', type=Path, default=DEFAULT_REPLAY)
    parser.add_argument('--summary', type=Path, help='Defaults to summary.json beside the recorded run')
    parser.add_argument('--output', type=Path, default=ROOT / 'docs/assets/mujoco-scene.json')
    parser.add_argument('--presentation-model', type=Path, default=ROOT / 'models/replay_scene_team_route.xml')
    args = parser.parse_args()
    export(args.model, args.replay, args.summary, args.output, args.presentation_model)


if __name__ == '__main__':
    main()
