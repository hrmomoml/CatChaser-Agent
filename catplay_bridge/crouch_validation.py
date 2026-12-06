"""BeyondMimic schema and real MuJoCo static geometry validation, not dynamic stability."""
import argparse
import ast
import hashlib
import importlib.util
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial import ConvexHull

from .prepare_crouch import TRAIN_REV, LAB_REV, ASSET_REV, verify_revision


def read_motion(path):
    with np.load(path, allow_pickle=False) as data:
        return {key: data[key].copy() for key in data.files}


def load_context(train):
    train = Path(train).resolve()
    lab = train / 'robolab'
    asset = lab / 'data/robots/roboparty/rpo'
    for path, revision in ((train, TRAIN_REV), (lab, LAB_REV), (asset, ASSET_REV)):
        verify_revision(path, revision)
    tree = ast.parse((lab / 'robolab/assets/robots/roboparty.py').read_text(encoding='utf-8'))
    assignment = next(n for n in tree.body if isinstance(n, ast.Assign)
                      and any(isinstance(t, ast.Name) and t.id == 'RPO_JOINT_ORDER' for t in n.targets))
    names = list(ast.literal_eval(assignment.value))
    bodies = ['base_link'] + [n.removesuffix('_joint') + '_link' for n in names]
    path = asset / 'urdf/rpo.urdf'
    spec = mujoco.MjSpec.from_file(str(path))
    spec.compiler.fusestatic = False
    spec.body('base_link').add_freejoint(name='root')
    # A declared 0.1 mm collision margin handles float32 roundoff at the sole.
    spec.worldbody.add_geom(name='validation_ground', type=mujoco.mjtGeom.mjGEOM_PLANE,
                            size=[2, 2, .1], margin=.0001)
    model = spec.compile()
    converter_path = lab / 'scripts/tools/hhtools/convert_motion.py'
    module_spec = importlib.util.spec_from_file_location('official_converter', converter_path)
    converter = importlib.util.module_from_spec(module_spec)
    module_spec.loader.exec_module(converter)
    urdf = ET.parse(path).getroot()
    velocities = {j.attrib['name']: float(j.find('limit').attrib['velocity'])
                  for j in urdf.findall('joint') if j.attrib['type'] == 'revolute'}
    return {'model': model, 'names': names, 'bodies': bodies, 'converter': converter,
            'velocity_limits': np.array([min(2., velocities[n]) for n in names])}


def support_margin(points, com):
    hull = ConvexHull(points)
    return float(-np.max(hull.equations[:, :2] @ com + hull.equations[:, 2]))


def check_support(points, com):
    margin = support_margin(points, com)
    if margin < .005:
        raise ValueError(f'COM outside required 5mm support margin: {margin}')
    return margin


def foot_vertices(model, data, foot):
    vertices = []
    for g in range(model.ngeom):
        if model.geom_bodyid[g] == foot and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            mesh = model.geom_dataid[g]
            start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
            vertices.append(model.mesh_vert[start:start + count] @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g])
    if not vertices:
        raise ValueError('Missing foot mesh')
    return np.concatenate(vertices)


def validate_motion(motion, context):
    names, bodies = context['names'], context['bodies']
    required = {'fps', 'joint_pos', 'joint_vel', 'body_pos_w', 'body_quat_w',
                'body_lin_vel_w', 'body_ang_vel_w', 'quaternion_order', 'joint_names', 'body_names'}
    if set(motion) != required:
        raise ValueError(f'Wrong NPZ keys: {set(motion) ^ required}')
    if motion['fps'].shape != (1,) or float(motion['fps'][0]) != 50.:
        raise ValueError('Expected 50Hz fps shape (1,)')
    if list(motion['joint_names']) != names or list(motion['body_names']) != bodies:
        raise ValueError('Joint/body names or ordering mismatch')
    if motion['quaternion_order'].shape != () or str(motion['quaternion_order']) != 'xyzw':
        raise ValueError('Expected scalar xyzw quaternion_order')
    n = len(motion['joint_pos'])
    if n < 151:
        raise ValueError('Clip too short for standing/hold/standing phases')
    shapes = {'joint_pos': (n, 23), 'joint_vel': (n, 23), 'body_pos_w': (n, 24, 3),
              'body_quat_w': (n, 24, 4), 'body_lin_vel_w': (n, 24, 3), 'body_ang_vel_w': (n, 24, 3)}
    for key, shape in shapes.items():
        if motion[key].shape != shape or motion[key].dtype != np.float32 or not np.isfinite(motion[key]).all():
            raise ValueError(f'Wrong shape/dtype or nonfinite values: {key}')
    if not np.allclose(np.linalg.norm(motion['body_quat_w'], axis=-1), 1., atol=1e-6):
        raise ValueError('Nonunit quaternion')
    model = context['model']
    joint_ids = np.array([model.joint(n).id for n in names])
    addresses = model.jnt_qposadr[joint_ids]
    bounds = model.jnt_range[joint_ids]
    q, qd = motion['joint_pos'], motion['joint_vel']
    if np.any(q < bounds[:, 0] - 1e-6) or np.any(q > bounds[:, 1] + 1e-6):
        raise ValueError('Joint limit violation')
    if np.any(np.abs(qd) > context['velocity_limits'] + 1e-6):
        raise ValueError('Joint velocity limit violation')
    if not np.allclose(qd, np.gradient(q.astype(float), .02, axis=0), atol=1e-5):
        raise ValueError('Joint velocity inconsistent with positions')
    if np.max(np.abs(q[0] - q[-1])) > 1e-5:
        raise ValueError('Clip does not return to standing')
    root = motion['body_pos_w'][:, 0]
    z = root[:, 2]
    depth = float(z.max() - z.min())
    if not .01999 <= depth <= .12001:
        raise ValueError('Depth outside 2..12cm')
    # Explicit initial/final stationary seconds and a continuous bottom hold >=1 second.
    bottom = np.flatnonzero(abs(z - z.min()) < 1e-6)
    if len(bottom) < 51 or np.any(np.diff(bottom) != 1):
        raise ValueError('Missing continuous bottom hold')
    if max(np.ptp(z[:51]), np.ptp(z[-51:])) > 1e-6 or abs(z[0] - z.max()) > 1e-6:
        raise ValueError('Missing standing endpoints')
    if np.any(np.diff(z[:bottom[0] + 1]) > 1e-6) or np.any(np.diff(z[bottom[-1]:]) < -1e-6):
        raise ValueError('Nonmonotonic descent/ascent')
    poses = np.column_stack((root, motion['body_quat_w'][:, 0], q))
    expected = context['converter'].convert_motion(model, names, bodies, poses, names, 50.)
    for key in ('body_pos_w', 'body_quat_w', 'body_lin_vel_w', 'body_ang_vel_w'):
        if not np.allclose(motion[key], expected[key], atol=2e-5, rtol=1e-5):
            raise ValueError(f'Upstream FK/velocity mismatch: {key}')
    data = mujoco.MjData(model)
    feet = [model.body(side + '_ankle_roll_link').id for side in ('left', 'right')]
    ground = model.geom('validation_ground').id
    base = model.body('base_link').id
    min_margin, max_gap, max_slip, max_tilt = float('inf'), 0., 0., 0.
    baseline = None
    for frame in range(n):
        data.qpos[:3] = root[frame]
        data.qpos[3:7] = motion['body_quat_w'][frame, 0][[3, 0, 1, 2]]
        data.qpos[addresses] = q[frame]
        mujoco.mj_forward(model, data)
        sole = []
        for foot in feet:
            v = foot_vertices(model, data, foot)
            min_z = float(v[:, 2].min())
            max_gap = max(max_gap, abs(min_z))
            if abs(min_z) > .0001:
                raise ValueError(f'Foot lifted/penetrating at frame {frame}: {min_z}')
            # Support polygon from the lowest 1mm sole slab, not ankle origins.
            sole.append(v[v[:, 2] < min_z + .001, :2])
            tilt = float(np.arccos(np.clip(data.xmat[foot].reshape(3, 3)[2, 2], -1., 1.)))
            max_tilt = max(max_tilt, tilt)
            if tilt > .001:
                raise ValueError(f'Foot not flat at frame {frame}')
        if baseline is None:
            baseline = data.xpos[feet].copy()
        slip = float(np.abs(data.xpos[feet] - baseline).max())
        max_slip = max(max_slip, slip)
        if slip > 1e-4:
            raise ValueError(f'Foot slip at frame {frame}')
        touched = set()
        for contact in data.contact[:data.ncon]:
            pair = [contact.geom1, contact.geom2]
            if ground in pair:
                other = pair[1] if pair[0] == ground else pair[0]
                body = model.geom_bodyid[other]
                if body not in feet:
                    raise ValueError(f'Nonfoot ground contact at frame {frame}')
                if abs(contact.dist) <= .0001:
                    touched.add(body)
            elif contact.dist < -.0001:
                raise ValueError(f'Self penetration at frame {frame}: {contact.dist}')
        if touched != set(feet):
            raise ValueError(f'Missing bilateral foot-plane contacts at frame {frame}')
        min_margin = min(min_margin, check_support(np.concatenate(sole), data.subtree_com[base, :2]))
    return {'frames': n, 'depth_m': depth, 'minimum_com_margin_m': min_margin,
            'maximum_sole_ground_distance_m': max_gap, 'maximum_foot_slip_m': max_slip,
            'maximum_foot_tilt_rad': max_tilt, 'max_joint_speed_rad_s': float(abs(qd).max()),
            'frames_with_both_feet_contact': n, 'self_penetration_over_0_1mm': False}


def validate_dataset(dataset, train):
    dataset = Path(dataset)
    context = load_context(train)
    manifest = json.loads((dataset / 'manifest.json').read_text(encoding='utf-8'))
    if (manifest['train_revision'], manifest['robolab_revision'], manifest['asset_revision']) != (TRAIN_REV, LAB_REV, ASSET_REV):
        raise ValueError('Dataset provenance mismatch')
    reports, pairs, filenames = [], set(), set()
    for clip in manifest['clips']:
        filename = clip['file']
        if Path(filename).name != filename or not filename.endswith('.npz') or filename in filenames:
            raise ValueError('Invalid/duplicate manifest filename')
        filenames.add(filename)
        path = dataset / filename
        if hashlib.sha256(path.read_bytes()).hexdigest() != clip['sha256']:
            raise ValueError(f'Hash mismatch: {filename}')
        csv_path = path.with_suffix('.csv')
        if hashlib.sha256(csv_path.read_bytes()).hexdigest() != clip['csv_sha256']:
            raise ValueError(f'CSV hash mismatch: {filename}')
        motion = read_motion(path)
        times, poses, names, fps = context['converter'].load_motion(csv_path)
        if names != context['names'] or fps != 50 or len(times) != clip['frames']:
            raise ValueError('CSV metadata mismatch')
        if not np.allclose(poses[:, 7:], motion['joint_pos'], atol=1e-7):
            raise ValueError('CSV and NPZ joint mismatch')
        if not np.allclose(poses[:, :3], motion['body_pos_w'][:, 0], atol=1e-7):
            raise ValueError('CSV and NPZ root mismatch')
        if not np.allclose(poses[:, 3:7], motion['body_quat_w'][:, 0], atol=1e-7):
            raise ValueError('CSV and NPZ root quaternion mismatch')
        report = validate_motion(motion, context)
        if abs(report['depth_m'] - clip['depth_m']) > 1e-6 or report['frames'] != clip['frames']:
            raise ValueError('Manifest and motion mismatch')
        transition = clip['transition_s']
        expected_times = np.arange(round((3 + 2 * transition) * 50) + 1) / 50
        if times.shape != expected_times.shape or not np.allclose(times, expected_times, atol=1e-7):
            raise ValueError('CSV clock/transition mismatch')
        pairs.add((round(report['depth_m'], 2), transition))
        reports.append({'file': filename, **report})
    if len(reports) != 12 or pairs != {(d / 100, s) for d in range(2, 13, 2) for s in (2., 3.)}:
        raise ValueError('Incomplete 6-depth/2-speed dataset')
    return {'status': 'static_geometry_validated', 'physics': 'MuJoCo mj_forward, all frames',
            'dynamic_rollout': 'NOT_RUN', 'training': 'NOT_RUN', 'contact_margin_m': .0001,
            'support_sole_slab_m': .001, 'required_com_margin_m': .005,
            'clips': reports}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', required=True, type=Path)
    parser.add_argument('--train-repo', required=True, type=Path)
    parser.add_argument('--report', required=True, type=Path)
    args = parser.parse_args()
    result = validate_dataset(args.dataset, args.train_repo)
    with args.report.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2)
    print(f'Validated {len(result["clips"])} clips; report: {args.report}')
