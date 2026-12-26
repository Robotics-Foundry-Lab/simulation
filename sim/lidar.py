"""RPLIDAR C1 (section 4.1) as RTX lidar; layout, noise and missing rays are added by sim_adapter."""

from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor, parse_generic_model_output_data
import numpy as np

from robot import BASE

CORE = 'omni:sensor:Core:'


class RtxLidar:

    def __init__(self, cfg):
        c, rate = cfg['lidar'], cfg['rates']['lidar']
        self.rays, self.far, self.period = c['rays'], c['far'], 1.0 / rate
        self.sensor = LidarSensor(Lidar(
            f'{BASE}/laser/rtx', tick_rate=float(rate),     # must equal scanRateBaseHz, else partial scans
            accumulate_outputs=True,
            attributes={
                CORE + 'scanType': 'ROTARY',
                CORE + 'rotationDirection': 'CCW',
                CORE + 'scanRateBaseHz': int(rate),
                CORE + 'patternFiringRateHz': rate * self.rays,
                CORE + 'numberOfEmitters': 1,
                CORE + 'numberOfChannels': 1,
                CORE + 'maxReturns': 1,
                CORE + 'minDistBetweenEchosM': 0.0,     # default 0.4, which also hides everything closer
                # sim_adapter adds the measured noise
                CORE + 'azimuthErrorStd': 0.0,
                CORE + 'rangeAccuracyM': 0.0,
                CORE + 'rangeResolutionM': 0.0005,
                CORE + 'minReflectance': 0.01,
                CORE + 'nearRangeM': float(c['near']),
                CORE + 'farRangeM': float(c['far']),
                CORE + 'emitterState:s001:azimuthDeg': [0.0],
                CORE + 'emitterState:s001:elevationDeg': [0.0],
                CORE + 'emitterState:s001:fireTimeNs': [0],
                CORE + 'emitterState:s001:channelId': [1],
            }), annotators=['generic-model-output'])
        self.last = None

    def read(self):
        """(start time, start angle, increment, ranges) of a new full turn in the laser frame, or None."""
        data, _ = self.sensor.get_data('generic-model-output')
        if data is None or not len(data):
            return None
        gmo = parse_generic_model_output_data(data)
        if gmo.numElements == 0 or gmo.timestampNs == self.last:
            return None
        self.last = gmo.timestampNs
        n = gmo.numElements
        azimuth, distance = np.radians(np.array(gmo.x[:n], float)), np.array(gmo.z[:n], np.float32)
        ranges = np.full(self.rays, np.inf, np.float32)
        step = 2 * np.pi / self.rays
        index = np.round((azimuth + np.pi) / step).astype(int) % self.rays
        hit = (distance > 0) & (distance < self.far)
        ranges[index[hit]] = distance[hit]
        # The time stamp of the renderer belongs to azimuth 0, the middle of the turn
        return gmo.timestampNs * 1e-9 - self.period / 2, -np.pi, step, ranges
