# The MIT License (MIT)
#
# Copyright (c) 2024 Kento Kawaharazuka
# Copyright (c) 2025 CoRE-MA-KING
# Copyright (c) 2026 RT Corporation
#
# Permission is hereby granted, free of charge, to any person obtaining a copy of
# this software and associated documentation files (the "Software"), to deal in
# the Software without restriction, including without limitation the rights to
# use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of
# the Software, and to permit persons to whom the Software is furnished to do so,
# subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
# FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
# COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
# IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
# CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

import os
import pprint

import numpy as np
import urdf_parser_py.urdf as urdf
from ament_index_python.packages import get_package_share_directory

from .parameters import parameters as P

# NOTE: torch is intentionally NOT imported at module level.
# The real-robot control loop only needs numpy + onnxruntime, which keeps
# memory usage and startup time low on small ARM boards
# (Raspberry Pi, ROCK 5B, ...). torch is imported lazily only by the
# TorchScript helpers (read_torch_policy / get_policy_output).


def get_can_device(motor_id):
    if 1 <= motor_id <= 6:
        return 'can0'
    if 7 <= motor_id <= 12:
        return 'can1'
    raise ValueError('Unsupported motor id: {}'.format(motor_id))


# copied from legged_gym
class normalization:
    class obs_scales:
        lin_vel = 2.0
        ang_vel = 0.25
        dof_pos = 1.0
        dof_vel = 0.05
        height_measurements = 5.0

    clip_observations = 100.0
    clip_actions = 100.0


def get_urdf_joint_params(urdf_path, joint_names):
    if isinstance(urdf_path, str) and urdf_path.endswith('.urdf'):
        robot_urdf = open(urdf_path, 'r', encoding='utf-8').read().encode()

    robot = urdf.Robot.from_xml_string(robot_urdf)
    # joint_params = {}
    joint_params = [None] * len(robot.joints)

    for joint in robot.joints:
        if joint.type == 'revolute' or joint.type == 'continuous':
            if joint.limit:
                index = joint_names.index(joint.name)
                joint_params[index] = (
                    joint.limit.lower,
                    joint.limit.upper,
                    joint.limit.effort,
                    joint.limit.velocity,
                )

    return joint_params


def test_get_urdf_joint_params():
    urdf_fullpath = os.path.join(
        get_package_share_directory('mujina_description'), 'urdf/mujina.urdf'
    )

    joint_names = [
        'RL_collar_joint',
        'RL_hip_joint',
        'RL_knee_joint',
        'RR_collar_joint',
        'RR_hip_joint',
        'RR_knee_joint',
        'FL_collar_joint',
        'FL_hip_joint',
        'FL_knee_joint',
        'FR_collar_joint',
        'FR_hip_joint',
        'FR_knee_joint',
    ]
    pprint.pprint(get_urdf_joint_params(urdf_fullpath, joint_names))


def read_torch_policy(policy_path):
    import torch

    policy = torch.jit.load(policy_path)
    policy.eval()
    return policy


def test_read_torch_policy():
    import torch

    policy_path = os.path.join(
        get_package_share_directory('mujina_control'),
        'models/policy.pt',
    )
    policy = read_torch_policy(policy_path)
    input_data = torch.randn(1, 45)

    with torch.no_grad():
        output = policy(input_data)
        print(output.numpy()[0])


# numpy versions of the isaacgym quaternion helpers (quat order: x, y, z, w)
def quat_rotate_inverse(q, v):
    """Rotate vector v by the inverse of quaternion q (xyzw)."""
    q_w = q[3]
    q_vec = q[:3]
    a = v * (2.0 * q_w**2 - 1.0)
    b = np.cross(q_vec, v) * q_w * 2.0
    c = q_vec * np.dot(q_vec, v) * 2.0
    return a - b + c


def quat_apply(q, v):
    """Rotate vector v by quaternion q (xyzw)."""
    xyz = q[:3]
    t = np.cross(xyz, v) * 2.0
    return v + q[3] * t + np.cross(xyz, t)


def wrap_to_pi(angles):
    angles = angles % (2 * np.pi)
    return angles - 2 * np.pi * (angles > np.pi)


_DEFAULT_DOF_POS = np.asarray(P.DEFAULT_ANGLE, dtype=np.float32)
_FORWARD_VEC = np.array([1.0, 0.0, 0.0], dtype=np.float32)
_GRAVITY_VEC = np.array([0.0, 0.0, -1.0], dtype=np.float32)


def get_policy_observation(
    base_quat_,
    # base_lin_vel_,
    base_ang_vel_,
    command_,
    dof_pos_,
    dof_vel_,
    actions_,
):
    """Build the (1, 45) float32 policy observation with numpy."""
    obs_scales = normalization.obs_scales

    base_quat = np.asarray(base_quat_, dtype=np.float32).reshape(-1)
    base_ang_vel = np.asarray(base_ang_vel_, dtype=np.float32).reshape(-1)
    command = np.array(command_, dtype=np.float32).reshape(-1)
    dof_pos = np.asarray(dof_pos_, dtype=np.float32).reshape(-1)
    dof_vel = np.asarray(dof_vel_, dtype=np.float32).reshape(-1)
    actions = np.asarray(actions_, dtype=np.float32).reshape(-1)

    # base_ang_vel = quat_rotate_inverse(base_quat, base_ang_vel)
    projected_gravity = quat_rotate_inverse(base_quat, _GRAVITY_VEC)

    if P.commands.heading_command:
        forward = quat_apply(base_quat, _FORWARD_VEC)
        heading = np.arctan2(forward[1], forward[0])
        command[2] = np.clip(
            0.5 * wrap_to_pi(command[3] - heading), -1.0, 1.0
        )

    obs = np.concatenate(
        (
            # base_lin_vel * obs_scales.lin_vel,  # 3D
            base_ang_vel * obs_scales.ang_vel,  # 3D
            projected_gravity,  # 3D
            command[:3],  # 3D
            (dof_pos - _DEFAULT_DOF_POS) * obs_scales.dof_pos,  # 12D
            dof_vel * obs_scales.dof_vel,  # 12D
            actions,  # 12D
            # is_standing,
        )
    ).astype(np.float32)
    return obs.reshape(1, -1)


def get_policy_output(policy, obs):
    """Run a TorchScript policy (obs: numpy array of shape (1, 45))."""
    import torch

    clip_obs = normalization.clip_observations
    obs = torch.from_numpy(np.clip(obs, -clip_obs, clip_obs))

    with torch.no_grad():
        actions = policy(obs).numpy()

    clip_actions = normalization.clip_actions
    actions = np.clip(actions, -clip_actions, clip_actions)
    return actions[0]  # reference angle [rad]


def test_get_policy_output():
    policy_path = os.path.join(
        get_package_share_directory('mujina_control'),
        'models/policy.pt',
    )
    policy = read_torch_policy(policy_path)
    base_quat = [0.0, 0.0, 0.0, 1.0]
    base_ang_vel = [0.0, 0.0, 0.0]
    command = [0.0, 0.0, 0.0, 0.0]
    dof_pos = P.DEFAULT_ANGLE
    dof_vel = [0] * 12
    actions = [0] * 12
    obs = get_policy_observation(
        base_quat,
        # base_lin_vel,
        base_ang_vel,
        command,
        dof_pos,
        dof_vel,
        actions,
    )
    print(obs[0])
    print(get_policy_output(policy, obs))


if __name__ == '__main__':
    print('# test_get_urdf_joint_params')
    test_get_urdf_joint_params()
    print('# test_read_torch_policy')
    test_read_torch_policy()
    print('# test_get_policy_output')
    test_get_policy_output()
