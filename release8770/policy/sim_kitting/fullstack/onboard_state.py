"""Hardware observation transport and nominal robot FK for the onboard workcell."""

from dataclasses import dataclass
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


@dataclass(frozen=True)
class MotorSample:
    time: float
    position: np.ndarray
    velocity: np.ndarray
    gyro: np.ndarray
    acceleration: np.ndarray


def add_encoders(root):
    sensors = root.find('sensor')
    for motor in root.find('actuator'):
        joint = motor.get('joint')
        ET.SubElement(sensors, 'jointpos', name='encoder_q_' + joint, joint=joint)
        ET.SubElement(sensors, 'jointvel', name='encoder_v_' + joint, joint=joint)


class MotorBus:
    """Read the modeled motor encoders and the two signals from the pelvis IMU."""

    def __init__(self, model):
        joints = [model.joint(int(i)).name for i in model.actuator_trnid[:, 0]]
        self.position = [model.sensor('encoder_q_' + n).adr.item() for n in joints]
        self.velocity = [model.sensor('encoder_v_' + n).adr.item() for n in joints]

    def read(self, data):
        return MotorSample(float(data.time), data.sensordata[self.position].copy(),
                           data.sensordata[self.velocity].copy(),
                           data.sensor('imu-pelvis-angular-velocity').data.copy(),
                           data.sensor('imu-pelvis-linear-acceleration').data.copy())


def robot_calibration_xml(xml):
    """Export the robot's nominal model without factory bodies or plant sensors."""
    root = ET.fromstring(xml)
    world = root.find('worldbody')
    robot = world.find("body[@name='pelvis']")
    for node in list(world):
        if node is not robot:
            world.remove(node)
    for node in list(root.find('sensor')):
        root.find('sensor').remove(node)
    return ET.tostring(root,encoding='unicode')


def calibration_model(xml):
    model = mujoco.MjModel.from_xml_string(robot_calibration_xml(xml))
    if model.nq != 7 + model.nu or model.nv != 6 + model.nu:
        raise ValueError('Expected a floating G1 with one measured hinge per motor.')
    return model


def rotation(quat):
    matrix = np.empty(9)
    mujoco.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)


def quaternion(matrix):
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, np.ascontiguousarray(matrix).ravel())
    return quat


class Odometry:
    """Dead reckoning from raw gyro, acceleration and stance-foot encoder FK."""

    def __init__(self):
        self.quat = np.array([1., 0., 0., 0.])
        self.pos = np.zeros(3)
        self.last_feet = None
        self.last_t = None

    def update(self, sample, model, fk, qadr, vadr):
        dt = 0 if self.last_t is None else sample.time - self.last_t
        self.last_t = sample.time
        accel = sample.acceleration
        gyro = sample.gyro
        R = rotation(self.quat)
        # Walking acceleration is only a weak pitch/roll reference. Heading is
        # established by the printed tags. No absolute yaw or base pose arrives.
        magnitude = np.linalg.norm(accel)
        if 8.7 < magnitude < 10.9:
            gyro = gyro + .30 * np.cross(accel / magnitude, R[2])
        if dt > 0:
            mujoco.mju_quatIntegrate(self.quat, gyro, dt)
        fk.time = sample.time
        fk.qpos[:3] = 0
        fk.qpos[3:7] = self.quat
        fk.qpos[qadr] = sample.position
        fk.qvel[:6] = np.r_[np.zeros(3), sample.gyro]
        fk.qvel[vadr] = sample.velocity
        mujoco.mj_kinematics(model, fk)
        feet = np.stack([fk.body(s+'_ankle_roll_link').xpos for s in ('left','right')])
        if self.last_feet is not None:
            foot = np.argmin((feet + self.last_feet)[:, 2])
            self.pos[:2] += (self.last_feet[foot] - feet[foot])[:2]
        self.pos[2] = .035 - feet[:, 2].min()
        self.last_feet = feet.copy()
        fk.qpos[:3] = self.pos
        mujoco.mj_kinematics(model, fk)
        mujoco.mj_camlight(model, fk)
