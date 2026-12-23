"""Unit tests for config-driven ESP32 telemetry RX and motor TX in amr_hardware.esp32_bridge."""

import copy
import os
import struct

import pytest
import yaml

from amr_hardware.esp32_bridge import (
    CMD_FLAG_BRAKE,
    CMD_FLAG_ESTOP,
    Esp32SerialBridge,
    FrameParser,
    FrameSchema,
    clamp_duty,
)


def _repo_config_dir():
    here = os.path.dirname(os.path.realpath(__file__))
    return os.path.abspath(os.path.join(here, '..', '..', '..', '..', 'config'))


def _load_repo_esp32_cfg():
    sensor_yaml = os.path.join(_repo_config_dir(), 'sensor_params.yaml')
    with open(sensor_yaml, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return data['sensors']['esp32_bridge']


def _load_repo_frame_cfg():
    return _load_repo_esp32_cfg()['frame']


def _load_repo_cmd_frame_cfg():
    return _load_repo_esp32_cfg()['cmd_frame']


SAMPLE_VALUES = {
    'imu.ax': 0.12,
    'imu.ay': -0.05,
    'imu.az': 9.81,
    'imu.gx': 0.01,
    'imu.gy': -0.02,
    'imu.gz': 0.25,
    'range.distance_m': 1.45,
    'encoders.left_ticks': 2048,
    'encoders.right_ticks': -512,
    'encoders.dt_ms': 20,
}


class FakeSerial:
    """In-memory serial double for testing Esp32SerialBridge without hardware or ROS 2."""

    def __init__(self, rx_bytes: bytes = b'', **_kwargs):
        self._rx = bytearray(rx_bytes)
        self.tx = bytearray()
        self.is_open = True

    @property
    def in_waiting(self) -> int:
        return len(self._rx)

    def read(self, size: int = 1) -> bytes:
        chunk = bytes(self._rx[:size])
        del self._rx[:size]
        return chunk

    def write(self, data: bytes) -> int:
        self.tx.extend(data)
        return len(data)

    def flush(self) -> None:
        pass

    def close(self) -> None:
        self.is_open = False


def test_binary_round_trip_with_repo_schema():
    schema = FrameSchema.from_config(_load_repo_frame_cfg())
    parser = FrameParser(schema)

    wire = schema.encode_frame(SAMPLE_VALUES)
    assert len(wire) == 42  # 4-byte header + 38-byte TelemetryPayload
    assert wire[:4] == bytes([0xAA, 0x55, 1, 38])

    frames = parser.feed(wire)
    assert len(frames) == 1
    assert parser.rx_ok == 1
    for key, expected in SAMPLE_VALUES.items():
        assert frames[0][key] == pytest.approx(expected, rel=1e-5, abs=1e-5)


def test_bad_version_and_length_rejected():
    schema = FrameSchema.from_config(_load_repo_frame_cfg())
    parser = FrameParser(schema)

    bad_ver = bytearray(schema.encode_frame(SAMPLE_VALUES))
    bad_ver[2] = 99
    assert parser.feed(bytes(bad_ver)) == []
    assert parser.rx_bad_version == 1

    bad_len = bytearray(schema.encode_frame(SAMPLE_VALUES))
    bad_len[3] = 5
    assert parser.feed(bytes(bad_len)) == []
    assert parser.rx_bad_length == 1


def test_partial_chunks_and_garbage_resync():
    schema = FrameSchema.from_config(_load_repo_frame_cfg())
    parser = FrameParser(schema)

    valid = schema.encode_frame(SAMPLE_VALUES)
    stream = b'\n[BOOT] Serial OK\r\n\x00\x13\xAA\x99garbage' + valid + b'\xFF\x01' + valid

    decoded = []
    for i in range(0, len(stream), 3):
        decoded.extend(parser.feed(stream[i : i + 3]))

    assert len(decoded) == 2
    assert parser.rx_ok == 2


def test_ascii_csv_mode():
    cfg = copy.deepcopy(_load_repo_frame_cfg())
    cfg['format'] = 'ascii_csv'
    schema = FrameSchema.from_config(cfg)
    parser = FrameParser(schema)

    wire = schema.encode_frame(SAMPLE_VALUES)
    frames = parser.feed(b'bad,line\n' + wire)
    assert len(frames) == 1
    assert parser.rx_ok == 1
    assert parser.rx_bad_length == 1
    assert frames[0]['range.distance_m'] == pytest.approx(1.45)


def test_motor_cmd_binary_matches_protocol_h():
    cmd_schema = FrameSchema.from_config(_load_repo_cmd_frame_cfg())
    wire = cmd_schema.encode_frame(
        {'left_duty': 0.45, 'right_duty': -0.30, 'flags': CMD_FLAG_BRAKE}
    )

    # Exact layout from firmware/include/protocol.h:
    # [0xBB][0x66][version=1][payload_len=9][left_duty:f32][right_duty:f32][flags:u8]
    assert len(wire) == 13
    assert wire[:4] == bytes([0xBB, 0x66, 1, 9])
    left_d, right_d, flags = struct.unpack('<ffB', wire[4:])
    assert left_d == pytest.approx(0.45, rel=1e-5)
    assert right_d == pytest.approx(-0.30, rel=1e-5)
    assert flags == CMD_FLAG_BRAKE


def test_motor_cmd_ascii_csv_prefix():
    cfg = copy.deepcopy(_load_repo_cmd_frame_cfg())
    cfg['format'] = 'ascii_csv'
    cmd_schema = FrameSchema.from_config(cfg)
    wire = cmd_schema.encode_frame({'left_duty': 0.5, 'right_duty': -0.25, 'flags': 0})
    assert wire == b'CMD,0.5,-0.25,0\n'


def test_clamp_duty():
    assert clamp_duty(1.8) == 1.0
    assert clamp_duty(-2.5) == -1.0
    assert clamp_duty(float('nan')) == 0.0
    assert clamp_duty(float('inf')) == 0.0
    assert clamp_duty(0.35) == pytest.approx(0.35)


def test_non_finite_float_payload_rejected():
    schema = FrameSchema.from_config(_load_repo_frame_cfg())
    parser = FrameParser(schema)

    bad_vals = dict(SAMPLE_VALUES)
    bad_vals['imu.ax'] = float('nan')
    assert parser.feed(schema.encode_frame(bad_vals)) == []
    assert parser.rx_bad_payload == 1
    assert parser.rx_ok == 0


def test_serial_bridge_rx_tx_and_estop():
    telem_schema = FrameSchema.from_config(_load_repo_frame_cfg())
    wire_rx = b'[BOOT] Serial OK\n' + telem_schema.encode_frame(SAMPLE_VALUES)
    fake = FakeSerial(rx_bytes=wire_rx)

    bridge = Esp32SerialBridge(
        config_dir=_repo_config_dir(),
        port='/dev/fake0',
        baud_rate=115200,
        serial_factory=lambda **kw: fake,
    )

    assert bridge.open(force=True) is True
    frames = bridge.poll_frames()
    assert len(frames) == 1
    assert bridge.seq == 1
    assert frames[0]['encoders.left_ticks'] == 2048
    assert frames[0]['encoders.right_ticks'] == -512

    written = bridge.send_motor_cmd(1.5, -0.4, CMD_FLAG_BRAKE)
    assert written == 13
    assert bridge.tx_ok == 1
    left_d, right_d, flags = struct.unpack('<ffB', bytes(fake.tx[4:13]))
    assert left_d == pytest.approx(1.0)  # clamped
    assert right_d == pytest.approx(-0.4, rel=1e-5)
    assert flags == CMD_FLAG_BRAKE

    estop_written = bridge.send_estop()
    assert estop_written == 13
    assert bridge.tx_ok == 2
    l_stop, r_stop, f_stop = struct.unpack('<ffB', bytes(fake.tx[17:26]))
    assert l_stop == 0.0
    assert r_stop == 0.0
    assert f_stop == CMD_FLAG_ESTOP

    bridge.close()
    assert bridge.is_open() is False
