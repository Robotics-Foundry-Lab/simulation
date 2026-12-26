import importlib.util
import math
import os
from pathlib import Path

from ddsm210_emulator.bus import Bus, crc8, frame, MOTORS, RPM
import pytest

ROBOT_CRC = Path(os.environ.get('ROBOT_WS', '/robot_ws')) / 'motor_control/src/roberta/roberta/crc8.py'


def drive(motor_id, rpm):
    value = int(round(rpm * 10)) & 0xFFFF
    return frame(motor_id, 0x64, value >> 8, value & 0xFF, 1, 3)


def ready_bus(**kw):
    bus = Bus(**kw)
    for m in MOTORS:
        assert bus.receive(frame(m, 0xA0, 2))[:3] == bytes([m, 0xA0, 2])
    return bus


def test_known_crc():
    assert crc8(b'123456789') == 0xA1          # check value of CRC-8/MAXIM


@pytest.mark.skipif(not ROBOT_CRC.exists(), reason='motor_control repo not there')
def test_crc_of_the_robot():
    spec = importlib.util.spec_from_file_location('robot_crc', ROBOT_CRC)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    for data in (b'', b'\x01\x64\xff\xce\x01\x03\0\0\0', bytes(range(9))):
        assert module.crc8(data) == crc8(data)


def test_forward_signs():
    bus = ready_bus(voltage=16.0)
    for m, (_, sign) in MOTORS.items():
        bus.receive(drive(m, sign * 100))
    command = bus.step(10.0)
    assert set(command) == {'front_left', 'rear_left', 'rear_right', 'front_right'}
    assert all(math.isclose(v, 100 * RPM) for v in command.values())
    for joint in command:
        bus.measure(joint, 100 * RPM, 0.0)
    reply = bus.receive(drive(2, -100))
    assert int.from_bytes(reply[2:4], 'big', signed=True) == -1000
    assert reply[9] == crc8(reply[:9]) and reply[8] == 0


def test_ramp_and_battery():
    bus = ready_bus(voltage=11.1, ramp_rpm_per_s=600)
    bus.receive(drive(1, 210))
    assert bus.step(0.1)['front_left'] == pytest.approx(60 * RPM)
    assert bus.step(10.0)['front_left'] == pytest.approx(11.1 * 14 * RPM)
    bus.voltage = 8.9
    assert bus.receive(drive(1, 210)) == b''
    assert bus.step(10.0)['front_left'] == 0


def test_faults():
    bus = ready_bus()
    bus.receive(drive(1, 50))
    bus.set_fault(1, 'no_reply')
    assert bus.receive(drive(1, 50)) == b''
    assert bus.receive(drive(4, 50)) != b''
    bus.set_fault(1, 'overcurrent')
    assert bus.receive(drive(1, 50))[8] == 0x02
    assert bus.step(10.0)['front_left'] == 0
    with pytest.raises(ValueError):
        bus.set_fault(1, 'fire')


def test_split_and_broken_frames():
    bus = ready_bus()
    f = drive(1, 10)
    assert bus.receive(f[:4]) == b''
    assert len(bus.receive(f[4:])) == 10
    assert len(bus.receive(b'\x55\x01' + f)) == 10     # garbage before a frame
    assert bus.bad_frames == 2


def test_position_counts():
    bus = ready_bus()
    bus.measure('front_left', 60 * RPM, 0.25)          # a quarter turn at 1 turn per second
    reply = bus.receive(drive(1, 60))
    assert int.from_bytes(reply[4:6], 'big') == 8192
