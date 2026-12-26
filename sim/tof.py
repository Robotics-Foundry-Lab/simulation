"""VL53L5CX (section 4.2): 1600 physics raycasts against the colliders; zones are made by sim_adapter."""

from isaacsim.sensors.experimental.physics import Raycast, RaycastSensor
import numpy as np

from robot import BASE
import simconfig


class Tof:

    def __init__(self, cfg, poses):
        rays = simconfig.tof_rays(cfg)
        self.shape, self.cos = rays.shape[:2], rays[..., 2]
        self.far = cfg['tof']['far'] * 1.5
        m, flat = poses['tof_frame'], rays.reshape(-1, 3)
        self.sensor = RaycastSensor(Raycast.create(
            f'{BASE}/tof_sensor', translations=[m[:3, 3].tolist()],
            orientations=[list(simconfig.matrix_to_quat(m))],
            min_range=cfg['tof']['near'], max_range=self.far,
            ray_origins=np.zeros_like(flat), ray_directions=flat))

    def read(self):
        """Distance along z of tof_frame per ray [n, n], inf without a hit; None if not ready."""
        r = self.sensor.get_sensor_reading()
        if not r.is_valid or len(r.depths) != self.cos.size:
            return None
        t = np.array(r.depths, np.float32).reshape(self.shape)
        return np.where((t > 0) & (t < self.far * 0.999), t * self.cos, np.inf).astype(np.float32)
