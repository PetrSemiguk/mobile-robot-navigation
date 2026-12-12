"""Thin wrapper around the CoppeliaSim ZMQ Remote API for the 4-wheel
skid-steer robot: wheel commands, pose, camera and proximity sensors."""

import logging

import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

log = logging.getLogger(__name__)


class RobotConnection:
    def __init__(self):
        self.client = RemoteAPIClient()
        self.sim = self.client.getObject('sim')

        self.chassis = self.sim.getObject('/Chassis')
        self.joints = {
            'fl': self.sim.getObject('/Chassis/joint_front_left'),
            'fr': self.sim.getObject('/Chassis/joint_front_right'),
            'bl': self.sim.getObject('/Chassis/joint_back_left'),
            'br': self.sim.getObject('/Chassis/joint_back_right'),
        }

        self.camera = None
        try:
            self.camera = self.sim.getObject('/Chassis/robot_camera')
        except Exception:
            log.info("Camera not found, video feed disabled.")

        self.prox = {}
        for name in ['prox_front', 'prox_left', 'prox_right']:
            try:
                self.prox[name] = self.sim.getObject('/Chassis/' + name)
            except Exception:
                pass

        if self.sim.getSimulationState() == self.sim.simulation_stopped:
            self.sim.startSimulation()

    def set_wheel_velocities(self, left_v, right_v):
        self.sim.setJointTargetVelocity(self.joints['fl'], left_v)
        self.sim.setJointTargetVelocity(self.joints['bl'], left_v)
        self.sim.setJointTargetVelocity(self.joints['fr'], right_v)
        self.sim.setJointTargetVelocity(self.joints['br'], right_v)

    def get_pose(self):
        try:
            pos = self.sim.getObjectPosition(self.chassis, -1)
            ori = self.sim.getObjectOrientation(self.chassis, -1)
            return pos[0], pos[1], ori[2]
        except Exception as e:
            log.info(f"get_pose error: {e}")
            return None

    def get_camera_image(self):
        if self.camera is None:
            return None
        try:
            img, resolution = self.sim.getVisionSensorImg(self.camera, 0)
            resX, resY = resolution[0], resolution[1]
            if len(img) != resX * resY * 3:
                return None
            arr = np.frombuffer(img, dtype=np.uint8).reshape((resY, resX, 3))
            return np.ascontiguousarray(np.flipud(arr))
        except Exception:
            try:
                img, resX, resY = self.sim.getVisionSensorCharImage(self.camera)
                arr = np.frombuffer(img, dtype=np.uint8).reshape((resY, resX, 3))
                return np.ascontiguousarray(np.flipud(arr))
            except Exception:
                return None

    def get_distance(self, name):
        if name not in self.prox:
            return None
        try:
            result, distance, _, _, _ = self.sim.checkProximitySensor(
                self.prox[name], self.sim.handle_all)
            return distance if result == 1 else None
        except Exception:
            return None
