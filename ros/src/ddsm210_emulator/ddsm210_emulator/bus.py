"""The four DDSM210 motors as seen on their serial bus. No ROS and no serial port in here."""

from dataclasses import dataclass, field
import math

FRAME_LEN = 10
CMD_DRIVE = 0x64
CMD_MODE = 0xA0
MODE_VELOCITY = 0x02
ERR_OVERCURRENT = 0x02
COUNTS_PER_TURN = 32768
RPM = 2 * math.pi / 60         # rad/s

# Motor ID -> (joint name, sign that makes "robot forward" positive), as in motor_control.py
MOTORS = {1: ('front_left', 1.0), 4: ('rear_left', 1.0), 2: ('rear_right', -1.0), 3: ('front_right', -1.0)}
FAULTS = ('none', 'no_reply', 'overcurrent', 'power_loss')


def crc8(data: bytes) -> int:
    """CRC-8/MAXIM."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8C if crc & 1 else crc >> 1
    return crc


def frame(*data) -> bytes:
    body = bytes(data) + bytes(FRAME_LEN - 1 - len(data))
    return body + bytes([crc8(body)])


@dataclass
class Motor:
    target: float = 0.0        # RPM, motor direction, as commanded
    setpoint: float = 0.0      # RPM after ramp and voltage limit
    measured: float = 0.0      # RPM from the simulator
    turns: float = 0.0         # position
    velocity_mode: bool = False
    fault: str = 'none'


@dataclass
class Bus:
    rpm_limit: float = 210.0
    rpm_per_volt: float = 14.0
    voltage: float = 11.1
    cutout_voltage: float = 9.0
    ramp_rpm_per_s: float = 600.0
    temperature: int = 30
    motors: dict = field(default_factory=lambda: {m: Motor() for m in MOTORS})
    buffer: bytes = b''
    bad_frames: int = 0

    @classmethod
    def from_config(cls, motor: dict) -> 'Bus':
        return cls(rpm_limit=motor['rpm_limit'], rpm_per_volt=motor['rpm_per_volt'],
                   voltage=motor['battery_voltage'], cutout_voltage=motor['cutout_voltage'],
                   ramp_rpm_per_s=motor['ramp_rpm_per_s'])

    @property
    def powered(self) -> bool:
        return self.voltage >= self.cutout_voltage

    def set_fault(self, motor_id: int, fault: str):
        if fault not in FAULTS:
            raise ValueError(f'Unknown fault {fault!r}, there are {", ".join(FAULTS)}')
        for m in MOTORS if motor_id == 0 else (motor_id,):      # 0 = all
            self.motors[m].fault = fault

    def receive(self, data: bytes) -> bytes:
        """Feed bytes from the host, return the replies."""
        self.buffer += data
        out = b''
        while len(self.buffer) >= FRAME_LEN:
            head = self.buffer[:FRAME_LEN]
            if head[9] != crc8(head[:9]):
                self.buffer = self.buffer[1:]                   # find the next frame
                self.bad_frames += 1
                continue
            self.buffer = self.buffer[FRAME_LEN:]
            out += self.handle(head)
        return out

    def handle(self, f: bytes) -> bytes:
        motor = self.motors.get(f[0])
        if motor is None or not self.powered or motor.fault in ('no_reply', 'power_loss'):
            return b''
        if f[1] == CMD_MODE:
            motor.velocity_mode = f[2] == MODE_VELOCITY
            return frame(f[0], CMD_MODE, f[2])
        if f[1] != CMD_DRIVE:
            return b''
        if motor.velocity_mode:
            rpm = int.from_bytes(f[2:4], 'big', signed=True) / 10
            motor.target = max(-self.rpm_limit, min(self.rpm_limit, rpm))
        speed = int(round(motor.measured * 10)) & 0xFFFF
        position = int(motor.turns * COUNTS_PER_TURN) % COUNTS_PER_TURN
        error = ERR_OVERCURRENT if motor.fault == 'overcurrent' else 0
        return frame(f[0], CMD_DRIVE, speed >> 8, speed & 0xFF, position >> 8, position & 0xFF, 0,
                     self.temperature, error)

    def step(self, dt: float) -> dict:
        """Advance the ramps by dt (simulated time); {joint: rad/s, robot forward positive}."""
        limit = min(self.rpm_limit, self.voltage * self.rpm_per_volt)
        command = {}
        for motor_id, (joint, sign) in MOTORS.items():
            m = self.motors[motor_id]
            stopped = not self.powered or m.fault in ('overcurrent', 'power_loss') or not m.velocity_mode
            goal = 0.0 if stopped else max(-limit, min(limit, m.target))
            change = self.ramp_rpm_per_s * dt
            m.setpoint += max(-change, min(change, goal - m.setpoint))
            command[joint] = sign * m.setpoint * RPM
        return command

    def measure(self, joint: str, velocity: float, dt: float):
        """True wheel speed from the simulator in rad/s, robot forward positive."""
        for motor_id, (name, sign) in MOTORS.items():
            if name == joint:
                m = self.motors[motor_id]
                m.measured = sign * velocity / RPM
                m.turns += m.measured / 60 * dt
