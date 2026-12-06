"""Generate synthetic RPO crouch references; geometry validation is not dynamic validation."""
import argparse
import ast
import csv
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

TRAIN_REV = '1d7fa2fbbd806d6fd38f808f647e5709a097808a'
LAB_REV = '5be222242215741734b6ba50c2460ec0c78d68d1'
ASSET_REV = '8e0f8f78903dc147a5c094c0fdc14b4a78f1b667'


def verify_revision(path, expected):
    actual = subprocess.check_output(['git', '-C', str(path), 'rev-parse', 'HEAD'], text=True).strip()
    if actual != expected:
        raise ValueError(f'{path}: expected {expected}, got {actual}')
    if subprocess.check_output(['git', '-C', str(path), 'diff', 'HEAD', '--name-only'], text=True).strip():
        raise ValueError(f'Upstream source has local changes: {path}')


def build(train, output):
    lab = train / 'robolab'
    asset = lab / 'data/robots/roboparty/rpo'
    for path, revision in ((train, TRAIN_REV), (lab, LAB_REV), (asset, ASSET_REV)):
        verify_revision(path, revision)
    if output.exists():
        raise FileExistsError(f'Use a new output directory: {output}')
    source = lab / 'robolab/assets/robots/roboparty.py'
    definitions = ast.parse(source.read_text(encoding='utf-8'))
    assignment = next(n for n in definitions.body if isinstance(n, ast.Assign)
                      and any(isinstance(t, ast.Name) and t.id == 'RPO_JOINT_ORDER' for t in n.targets))
    names = list(ast.literal_eval(assignment.value))
    bodies = ['base_link'] + [n.removesuffix('_joint') + '_link' for n in names]
    converter_path = lab / 'scripts/tools/hhtools/convert_motion.py'
    spec = importlib.util.spec_from_file_location('official_motion_converter', converter_path)
    converter = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(converter)
    robot = mujoco.MjSpec.from_file(str(asset / 'urdf/rpo.urdf'))
    robot.compiler.fusestatic = False
    robot.body('base_link').add_freejoint(name='root')
    model = robot.compile()
    data = mujoco.MjData(model)
    joint_ids = np.array([model.joint(n).id for n in names])
    addresses = model.jnt_qposadr[joint_ids]
    limits = model.jnt_range[joint_ids]
    initial = np.zeros(len(names))
    for side in ('left', 'right'):
        for suffix, value in (('thigh_pitch', -.1), ('knee', .3), ('ankle_pitch', -.2),
                              ('arm_pitch', .18), ('arm_roll', .06 if side == 'left' else -.06),
                              ('elbow_pitch', .78)):
            initial[names.index(f'{side}_{suffix}_joint')] = value
    data.qpos[:7] = [0, 0, .75, 1, 0, 0, 0]
    data.qpos[addresses] = initial
    mujoco.mj_forward(model, data)
    feet = [model.body(f'{side}_ankle_roll_link').id for side in ('left', 'right')]
    # Set the minimum foot collision mesh vertex to z=0 in the reference pose.
    vertices = []
    for g in range(model.ngeom):
        if model.geom_bodyid[g] in feet and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            mesh = model.geom_dataid[g]
            start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
            vertices.append(model.mesh_vert[start:start + count] @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g])
    if not vertices:
        raise ValueError('No foot collision meshes found')
    data.qpos[2] -= min(v[:, 2].min() for v in vertices)
    mujoco.mj_forward(model, data)
    root_z = float(data.qpos[2])
    targets = data.xpos[feet].copy()
    rotations = data.xmat[feet].reshape(-1, 3, 3).copy()
    legs = np.array([i for i, n in enumerate(names) if any(s in n for s in ('thigh', 'knee', 'ankle'))])
    output.mkdir(parents=True)
    report = {'type': 'synthetic_kinematic_reference', 'dynamic_validation': 'NOT_RUN',
              'training_validation': 'NOT_RUN', 'train_revision': TRAIN_REV, 'robolab_revision': LAB_REV,
              'asset_revision': ASSET_REV, 'converter_sha256': hashlib.sha256(converter_path.read_bytes()).hexdigest(),
              'fps': 50, 'root_standing_height_m': root_z, 'pelvis_retreat_per_depth': .5, 'clips': []}
    for depth in (.02, .04, .06, .08, .10, .12):
        # Two pacing variants; keep complete sequences separate during evaluation.
        for transition in (2., 3.):
            duration = 3 + 2 * transition
            times = np.arange(round(duration * 50) + 1) / 50
            down = np.clip((times - 1) / transition, 0, 1)
            up = np.clip((times - 2 - transition) / transition, 0, 1)
            smooth = lambda x: x**3 * (10 - 15*x + 6*x*x)
            heights = root_z - depth * (smooth(down) - smooth(up))
            rows, max_error, max_angle = [], 0., 0.
            q = initial.copy()
            def residual(values):
                data.qpos[addresses[legs]] = values
                mujoco.mj_kinematics(model, data)
                position = data.xpos[feet] - targets
                rotation = [Rotation.from_matrix(data.xmat[f].reshape(3, 3) @ rotations[i].T).as_rotvec()
                            for i, f in enumerate(feet)]
                return np.r_[position.ravel(), np.array(rotation).ravel()]
            for z in heights:
                # Explicit squat geometry: hips retreat half the vertical descent.
                # Pure vertical descent saturates the RPO ankle limit near 8.5cm.
                x = -.5 * (root_z - z)
                data.qpos[:7] = [x, 0, z, 1, 0, 0, 0]
                data.qpos[addresses] = q
                solution = least_squares(residual, q[legs], bounds=(limits[legs, 0], limits[legs, 1]),
                                         ftol=1e-11, xtol=1e-11, gtol=1e-11, max_nfev=100)
                error = residual(solution.x)
                if not solution.success or np.max(np.abs(error)) > 1e-5:
                    raise RuntimeError(f'IK failed at height {z}: {solution.message}; error={error}')
                max_error = max(max_error, float(np.max(np.abs(error[:6]))))
                max_angle = max(max_angle, float(np.max(np.abs(error[6:]))))
                q[legs] = solution.x
                rows.append(np.r_[x, 0, z, 0, 0, 0, 1, q])
            poses = np.array(rows)
            motion = converter.convert_motion(model, names, bodies, poses, names, 50.)
            velocity = float(np.abs(motion['joint_vel']).max())
            if not np.isfinite(poses).all() or velocity > 2. or np.max(np.abs(poses[0] - poses[-1])) > 1e-5:
                raise RuntimeError('Nonfinite, discontinuous, or excessive-velocity trajectory')
            if np.any(poses[:, 7:] < limits[:, 0] - 1e-6) or np.any(poses[:, 7:] > limits[:, 1] + 1e-6):
                raise RuntimeError('Joint limit violation')
            stem = f'rpo_crouch_{round(depth*100):02d}cm_{int(transition)}s'
            npz = output / (stem + '.npz')
            np.savez_compressed(npz, **motion)
            with (output / (stem + '.csv')).open('w', newline='', encoding='utf-8') as stream:
                stream.write('# sample_rate: 50\n# source: synthetic_kinematic_reference\n')
                writer = csv.writer(stream)
                writer.writerow(['time', 'root_x', 'root_y', 'root_z', 'root_qx', 'root_qy', 'root_qz', 'root_qw'] + ['dof_'+n for n in names])
                writer.writerows(np.column_stack((times, poses)))
            # Read the exported artifact back; assert schema, numerical values and names.
            with np.load(npz, allow_pickle=False) as saved:
                for key, value in motion.items():
                    np.testing.assert_array_equal(saved[key], value)
            report['clips'].append({'file': npz.name, 'frames': len(times), 'depth_m': depth,
                                    'transition_s': transition, 'foot_position_error_m': max_error,
                                    'foot_rotation_error_rad': max_angle, 'max_joint_speed_rad_s': velocity,
                                    'sha256': hashlib.sha256(npz.read_bytes()).hexdigest(),
                                    'csv_sha256': hashlib.sha256(npz.with_suffix('.csv').read_bytes()).hexdigest()})
    (output / 'manifest.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--train-repo', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    build(args.train_repo.resolve(), args.output.resolve())
