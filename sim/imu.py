"""IMU of the camera (section 4.4): raw values in its optical frame, noise is added by sim_adapter."""

from isaacsim.sensors.experimental.physics import IMU, IMUSensor

from robot import BASE
import simconfig


class Imu:

    def __init__(self, poses):
        m = poses['imu']
        self.sensor = IMUSensor(IMU.create(f'{BASE}/imu_sensor', translations=[m[:3, 3].tolist()],
                                           orientations=[list(simconfig.matrix_to_quat(m))]))

    def read(self):
        """(specific force, angular velocity) or None."""
        r = self.sensor.get_sensor_reading()
        if not r.is_valid:
            return None
        return ((r.linear_acceleration_x, r.linear_acceleration_y, r.linear_acceleration_z),
                (r.angular_velocity_x, r.angular_velocity_y, r.angular_velocity_z))
