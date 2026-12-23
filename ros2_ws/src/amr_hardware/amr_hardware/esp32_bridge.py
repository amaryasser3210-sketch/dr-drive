"""Single-owner ESP32 UART bridge (ROS 2 node + standalone ROS-free CLI).

Owns the serial port to the ESP32, parses config-defined binary or ASCII CSV
telemetry frames (0xAA 0x55) from config/sensor_params.yaml, and encodes motor
command frames (0xBB 0x66) matching firmware/include/protocol.h.

Can run in two modes:
  1. ROS 2 node (default when rclpy is installed):
       publishes decoded packets as JSON on raw_topic (/hw/esp32/packet) and
       subscribes to cmd_topic (/hw/esp32/motor_cmd) for motor commands.
  2. Standalone CLI (automatic when rclpy is not installed, or via --standalone):
       python3 ros2_ws/src/amr_hardware/amr_hardware/esp32_bridge.py --help
"""

import argparse
from dataclasses import dataclass
import json
import math
import os
import select
import struct
import sys
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    _HAS_ROS2 = True
except ImportError:
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    String = None  # type: ignore[assignment]
    _HAS_ROS2 = False

try:
    from .config_loader import load_sensor_params, require_key
except ImportError:
    _THIS_DIR = os.path.dirname(os.path.realpath(__file__))
    if _THIS_DIR not in sys.path:
        sys.path.insert(0, _THIS_DIR)
    from config_loader import load_sensor_params, require_key  # type: ignore[no-redef]


CMD_FLAG_ESTOP = 0x01
CMD_FLAG_BRAKE = 0x02

TYPE_FORMATS: Dict[str, Tuple[str, type]] = {
    'int8': ('b', int),
    'uint8': ('B', int),
    'int16': ('h', int),
    'uint16': ('H', int),
    'int32': ('i', int),
    'uint32': ('I', int),
    'float32': ('f', float),
    'float64': ('d', float),
}


@dataclass(frozen=True)
class FieldSpec:
    """Single field entry in sensors.esp32_bridge.frame/cmd_frame.fields."""

    name: str
    field_type: str
    unit: str = ''
    optional: bool = False


class FrameSchema:
    """Compiled representation of an ESP32 wire frame (telemetry or command, no CRC)."""

    def __init__(
        self,
        frame_format: str,
        version: int,
        little_endian: bool,
        header: bytes,
        fields: List[FieldSpec],
        ascii_prefix: str = '',
    ):
        if frame_format not in ('binary', 'ascii_csv'):
            raise ValueError(
                f"Unsupported frame format '{frame_format}' (expected binary | ascii_csv)"
            )
        if frame_format == 'binary' and not header:
            raise ValueError('Binary frame format requires non-empty header bytes')
        if not fields:
            raise ValueError('Frame schema requires at least one field')

        self.frame_format = frame_format
        self.version = int(version)
        self.little_endian = bool(little_endian)
        self.header = bytes(header)
        self.fields = fields
        self.ascii_prefix = str(ascii_prefix)

        endian_prefix = '<' if self.little_endian else '>'
        fmt_chars = []
        for field in self.fields:
            if field.field_type not in TYPE_FORMATS:
                raise ValueError(
                    f"Unsupported field type '{field.field_type}' for field '{field.name}'"
                )
            fmt_chars.append(TYPE_FORMATS[field.field_type][0])

        self.payload_struct = struct.Struct(endian_prefix + ''.join(fmt_chars))
        self.payload_size = self.payload_struct.size

    @classmethod
    def from_config(cls, cfg: Dict[str, Any]) -> 'FrameSchema':
        """Build a FrameSchema from sensors.esp32_bridge.frame or cmd_frame."""
        for key in ('format', 'version', 'little_endian', 'header', 'fields'):
            if key not in cfg:
                raise KeyError(f"Missing required key '{key}' in esp32_bridge frame config")

        raw_header = cfg['header']
        if not isinstance(raw_header, list):
            raise ValueError('esp32_bridge frame header must be a list of byte integers')
        header_bytes = bytes(int(b) & 0xFF for b in raw_header)

        fields = [
            FieldSpec(
                name=str(entry['name']),
                field_type=str(entry['type']),
                unit=str(entry.get('unit', '')),
                optional=bool(entry.get('optional', False)),
            )
            for entry in cfg['fields']
        ]

        return cls(
            frame_format=str(cfg['format']),
            version=int(cfg['version']),
            little_endian=bool(cfg['little_endian']),
            header=header_bytes,
            fields=fields,
            ascii_prefix=str(cfg.get('ascii_prefix', '')),
        )

    def encode_frame(self, values: Dict[str, Any]) -> bytes:
        """Encode a dict of field values into a wire frame (binary or ascii_csv)."""
        ordered_vals = []
        for field in self.fields:
            if field.name not in values:
                raise KeyError(f"Missing value for field '{field.name}'")
            py_type = TYPE_FORMATS[field.field_type][1]
            ordered_vals.append(py_type(values[field.name]))

        if self.frame_format == 'ascii_csv':
            line = self.ascii_prefix + ','.join(str(v) for v in ordered_vals) + '\n'
            return line.encode('ascii')

        payload = self.payload_struct.pack(*ordered_vals)
        return self.header + bytes([self.version & 0xFF, len(payload) & 0xFF]) + payload


class FrameParser:
    """Streaming parser for [header][version:u8][payload_len:u8][payload...] or ASCII CSV."""

    def __init__(self, schema: FrameSchema):
        self.schema = schema
        self._buf = bytearray()
        self.rx_ok = 0
        self.rx_bad_version = 0
        self.rx_bad_length = 0
        self.rx_bad_payload = 0

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, chunk: bytes) -> List[Dict[str, Any]]:
        if not chunk:
            return []
        self._buf.extend(chunk)
        if self.schema.frame_format == 'ascii_csv':
            return self._parse_ascii_csv()
        return self._parse_binary()

    def _parse_ascii_csv(self) -> List[Dict[str, Any]]:
        decoded: List[Dict[str, Any]] = []
        prefix = self.schema.ascii_prefix
        while b'\n' in self._buf:
            idx = self._buf.index(b'\n')
            raw_line = bytes(self._buf[:idx]).strip()
            del self._buf[: idx + 1]
            if not raw_line:
                continue
            try:
                text = raw_line.decode('ascii')
            except UnicodeDecodeError:
                self.rx_bad_length += 1
                continue
            if prefix:
                if not text.startswith(prefix):
                    continue
                text = text[len(prefix) :]
            parts = text.split(',')
            if len(parts) != len(self.schema.fields):
                self.rx_bad_length += 1
                continue
            try:
                record = {
                    field.name: TYPE_FORMATS[field.field_type][1](token.strip())
                    for field, token in zip(self.schema.fields, parts)
                }
            except ValueError:
                self.rx_bad_length += 1
                continue
            self.rx_ok += 1
            decoded.append(record)
        return decoded

    def _parse_binary(self) -> List[Dict[str, Any]]:
        decoded: List[Dict[str, Any]] = []
        header = self.schema.header
        hdr_len = len(header)

        while True:
            start = self._buf.find(header)
            if start == -1:
                if len(self._buf) >= hdr_len:
                    del self._buf[: len(self._buf) - (hdr_len - 1)]
                break
            if start > 0:
                del self._buf[:start]

            if len(self._buf) < hdr_len + 2:
                break

            version = self._buf[hdr_len]
            payload_len = self._buf[hdr_len + 1]

            if version != self.schema.version:
                self.rx_bad_version += 1
                del self._buf[:1]
                continue

            if payload_len != self.schema.payload_size:
                self.rx_bad_length += 1
                del self._buf[:1]
                continue

            total_len = hdr_len + 2 + payload_len
            if len(self._buf) < total_len:
                break

            payload = bytes(self._buf[hdr_len + 2 : total_len])
            values = self.schema.payload_struct.unpack(payload)
            del self._buf[:total_len]

            if any(isinstance(v, float) and not math.isfinite(v) for v in values):
                self.rx_bad_payload += 1
                continue

            self.rx_ok += 1
            decoded.append(
                {field.name: val for field, val in zip(self.schema.fields, values)}
            )

        return decoded


def clamp_duty(value: float) -> float:
    """Clamp normalized motor duty to [-1.0, 1.0], mapping NaN/inf to 0.0."""
    val = float(value)
    if not math.isfinite(val):
        return 0.0
    return max(-1.0, min(1.0, val))


class Esp32SerialBridge:
    """ROS-free ESP32 UART transport for telemetry RX (0xAA 0x55) and motor TX (0xBB 0x66)."""

    def __init__(
        self,
        config_dir: Optional[str] = None,
        port: Optional[str] = None,
        baud_rate: Optional[int] = None,
        serial_factory: Optional[Callable[..., Any]] = None,
    ):
        sensors_cfg = load_sensor_params(config_dir)
        cfg = require_key(sensors_cfg, 'esp32_bridge', 'sensor_params.yaml:sensors')

        self.port = str(port) if port else str(require_key(cfg, 'port', 'sensors.esp32_bridge'))
        self.baud_rate = (
            int(baud_rate)
            if baud_rate is not None
            else int(require_key(cfg, 'baud_rate', 'sensors.esp32_bridge'))
        )
        self.timeout_s = float(require_key(cfg, 'timeout_ms', 'sensors.esp32_bridge')) / 1000.0
        self.reconnect_interval_s = float(
            require_key(cfg, 'reconnect_interval_s', 'sensors.esp32_bridge')
        )
        self.raw_topic = str(require_key(cfg, 'raw_topic', 'sensors.esp32_bridge'))
        self.cmd_topic = str(require_key(cfg, 'cmd_topic', 'sensors.esp32_bridge'))

        frame_cfg = require_key(cfg, 'frame', 'sensors.esp32_bridge')
        cmd_frame_cfg = require_key(cfg, 'cmd_frame', 'sensors.esp32_bridge')
        self.keepalive_hz = float(
            require_key(cmd_frame_cfg, 'keepalive_hz', 'sensors.esp32_bridge.cmd_frame')
        )

        self.schema = FrameSchema.from_config(frame_cfg)
        self.cmd_schema = FrameSchema.from_config(cmd_frame_cfg)
        self.parser = FrameParser(self.schema)

        self._serial_factory = serial_factory
        self._serial: Optional[Any] = None
        self._last_open_attempt = 0.0
        self.seq = 0
        self.tx_ok = 0

    def is_open(self) -> bool:
        return self._serial is not None and bool(getattr(self._serial, 'is_open', False))

    def open(self, force: bool = False) -> bool:
        if self.is_open():
            return True
        now = time.monotonic()
        if not force and (now - self._last_open_attempt < self.reconnect_interval_s):
            return False
        self._last_open_attempt = now

        factory = self._serial_factory
        if factory is None:
            try:
                import serial  # Lazy import so unit tests work without pyserial installed
            except ImportError as exc:
                raise RuntimeError(
                    'pyserial is required for esp32_bridge. '
                    'Install with: sudo apt install python3-serial'
                ) from exc
            factory = serial.Serial

        try:
            self._serial = factory(
                port=self.port,
                baudrate=self.baud_rate,
                timeout=self.timeout_s,
            )
            self.parser.reset()
            return True
        except Exception:
            self._serial = None
            return False

    def close(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None

    def encode_motor_cmd(self, left_duty: float, right_duty: float, flags: int = 0) -> bytes:
        """Encode a Pi 4 -> ESP32 motor command frame using the SSOT cmd_frame schema."""
        return self.cmd_schema.encode_frame(
            {
                'left_duty': clamp_duty(left_duty),
                'right_duty': clamp_duty(right_duty),
                'flags': int(flags) & 0xFF,
            }
        )

    def send_motor_cmd(self, left_duty: float, right_duty: float, flags: int = 0) -> int:
        """Send a motor command frame over UART. Returns bytes written (0 if disconnected)."""
        if not self.is_open() and not self.open():
            return 0
        wire = self.encode_motor_cmd(left_duty, right_duty, flags)
        try:
            written = self._serial.write(wire)
            flush = getattr(self._serial, 'flush', None)
            if callable(flush):
                flush()
            self.tx_ok += 1
            return len(wire) if written is None else int(written)
        except Exception:
            self.close()
            return 0

    def send_estop(self) -> int:
        """Immediately send an E-STOP motor command frame (0.0, 0.0, CMD_FLAG_ESTOP)."""
        return self.send_motor_cmd(0.0, 0.0, CMD_FLAG_ESTOP)

    def poll_raw(self) -> bytes:
        """Read available raw bytes from UART (returns b'' if disconnected or empty)."""
        if not self.is_open() and not self.open():
            return b''
        try:
            waiting = getattr(self._serial, 'in_waiting', 0)
            chunk = self._serial.read(waiting if waiting > 0 else 1)
            return bytes(chunk) if chunk else b''
        except Exception:
            self.close()
            return b''

    def poll_frames(self, raw_callback: Optional[Callable[[bytes], None]] = None) -> List[Dict[str, Any]]:
        """Read from UART and return any newly decoded telemetry frames."""
        chunk = self.poll_raw()
        if not chunk:
            return []
        if raw_callback is not None:
            raw_callback(chunk)
        frames = self.parser.feed(chunk)
        self.seq += len(frames)
        return frames


if _HAS_ROS2:

    class Esp32BridgeNode(Node):
        """ROS 2 UART bridge node: publishes /hw/esp32/packet and subscribes to /hw/esp32/motor_cmd."""

        def __init__(self):
            super().__init__('esp32_bridge')

            self.declare_parameter('config_dir', '')
            config_dir = str(self.get_parameter('config_dir').value) or None

            self.bridge = Esp32SerialBridge(config_dir=config_dir)
            self.port = self.bridge.port
            self.baud_rate = self.bridge.baud_rate
            self.schema = self.bridge.schema
            self.parser = self.bridge.parser
            self._was_open = False
            self._seq = 0

            self.packet_pub = self.create_publisher(String, self.bridge.raw_topic, 20)
            self.cmd_sub = self.create_subscription(
                String, self.bridge.cmd_topic, self._on_motor_cmd, 10
            )
            self._poll_timer = self.create_timer(0.005, self._poll_uart)

            self.get_logger().info(
                f'esp32_bridge started (port={self.bridge.port}, baud={self.bridge.baud_rate}, '
                f'format={self.bridge.schema.frame_format}, rx={self.bridge.raw_topic}, '
                f'tx={self.bridge.cmd_topic})'
            )

        def _on_motor_cmd(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
                left_duty = float(data['left_duty'])
                right_duty = float(data['right_duty'])
                flags = int(data.get('flags', 0))
            except (ValueError, KeyError, TypeError) as exc:
                self.get_logger().warn(f'Invalid motor_cmd JSON: {exc}')
                return
            self.bridge.send_motor_cmd(left_duty, right_duty, flags)

        def _poll_uart(self) -> None:
            if not self.bridge.is_open():
                if not self.bridge.open():
                    if self._was_open:
                        self._was_open = False
                        self.get_logger().warn(
                            f'Lost ESP32 serial connection on {self.bridge.port}; retrying every '
                            f'{self.bridge.reconnect_interval_s:.1f}s'
                        )
                    return

            if not self._was_open:
                self._was_open = True
                self.get_logger().info(f'Connected to ESP32 on {self.bridge.port}')

            for fields in self.bridge.poll_frames():
                self._seq += 1
                payload = {
                    'stamp_ns': self.get_clock().now().nanoseconds,
                    'seq': self._seq,
                    'fields': fields,
                }
                msg = String()
                msg.data = json.dumps(payload, separators=(',', ':'))
                self.packet_pub.publish(msg)

        def destroy_node(self):
            if self.bridge.is_open():
                self.bridge.send_estop()
            self.bridge.close()
            return super().destroy_node()


def _format_telemetry_line(seq: int, fields: Dict[str, Any]) -> str:
    """Format decoded telemetry fields into a compact single-line bench printout."""
    if 'imu.ax' in fields and 'encoders.left_ticks' in fields:
        return (
            f'#{seq:05d} | '
            f"IMU a=({fields.get('imu.ax', 0.0):6.2f},{fields.get('imu.ay', 0.0):6.2f},"
            f"{fields.get('imu.az', 0.0):6.2f}) "
            f"g=({fields.get('imu.gx', 0.0):6.2f},{fields.get('imu.gy', 0.0):6.2f},"
            f"{fields.get('imu.gz', 0.0):6.2f}) | "
            f"US={fields.get('range.distance_m', 0.0):5.3f}m | "
            f"ENC L={fields.get('encoders.left_ticks', 0):6d} "
            f"R={fields.get('encoders.right_ticks', 0):6d} "
            f"dt={fields.get('encoders.dt_ms', 0):3d}ms"
        )
    kv = ' '.join(
        f'{k}={v:.3f}' if isinstance(v, float) else f'{k}={v}' for k, v in fields.items()
    )
    return f'#{seq:05d} | {kv}'


def _parse_cmd_pair(spec: str) -> Tuple[float, float]:
    parts = [p.strip() for p in spec.split(',')]
    if len(parts) != 2:
        raise argparse.ArgumentTypeError("Expected 'left_duty,right_duty' (e.g. 0.4,0.4)")
    try:
        return clamp_duty(float(parts[0])), clamp_duty(float(parts[1]))
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f'Invalid float duty in {spec!r}') from exc


def _build_standalone_argparser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Standalone (ROS-free) ESP32 UART telemetry & motor command test CLI.'
    )
    parser.add_argument(
        '--standalone',
        action='store_true',
        help='Force standalone CLI mode even when ROS 2 (rclpy) is installed.',
    )
    parser.add_argument(
        '--config-dir',
        default=None,
        help='Path to SSOT config/ directory (auto-detected from repo root by default).',
    )
    parser.add_argument(
        '--port',
        default=None,
        help='Override serial port from config/sensor_params.yaml (e.g. /dev/serial0).',
    )
    parser.add_argument(
        '--baud',
        type=int,
        default=None,
        help='Override baud rate from config/sensor_params.yaml (default: 115200).',
    )
    parser.add_argument(
        '--json',
        action='store_true',
        dest='as_json',
        help='Print decoded frames as compact JSON lines (same schema as /hw/esp32/packet).',
    )
    parser.add_argument(
        '--count',
        type=int,
        default=0,
        help='Exit after receiving N valid telemetry frames (0 = continuous until Ctrl+C).',
    )
    parser.add_argument(
        '--raw',
        action='store_true',
        help='Hex-dump raw incoming UART bytes (useful for debugging wiring/framing).',
    )
    parser.add_argument(
        '--cmd',
        type=_parse_cmd_pair,
        default=None,
        metavar='L,R',
        help='Send motor duty L,R in [-1.0,1.0] (e.g. --cmd 0.4,0.4) at keepalive_hz.',
    )
    parser.add_argument(
        '--duration',
        type=float,
        default=2.0,
        help='Duration in seconds for --cmd before automatic E-STOP (0 = until Ctrl+C).',
    )
    parser.add_argument(
        '--brake',
        action='store_true',
        help='Set CMD_FLAG_BRAKE (0x02) on motor command frames.',
    )
    parser.add_argument(
        '--interactive',
        action='store_true',
        help='Interactive keyboard motor control + live sensor telemetry over binary UART.',
    )
    parser.add_argument(
        '--duty',
        type=float,
        default=0.4,
        help='Default duty [0.0..1.0] for --interactive keys w/x/a/d/l/k (default: 0.4).',
    )
    return parser


def _print_interactive_help(duty: float) -> None:
    print(
        '\n--- Interactive ESP32 UART Bridge Test (0xAA 0x55 RX / 0xBB 0x66 TX) ---\n'
        f'  w / x       : Forward (+{duty:.2f}) / Reverse (-{duty:.2f})\n'
        f'  a / d       : Spin Left / Spin Right ({duty:.2f})\n'
        f'  l / k       : Left motor only / Right motor only (+{duty:.2f})\n'
        '  m <L> <R>   : Custom duty [-1.0..1.0], e.g. m 0.35 -0.35\n'
        '  0 / Enter   : STOP (sends E-STOP frame)\n'
        '  s           : Toggle live telemetry printout\n'
        '  h           : Show this help\n'
        '  q           : Quit (sends E-STOP)\n'
        '------------------------------------------------------------------------\n',
        flush=True,
    )


def run_standalone(argv: Optional[List[str]] = None) -> int:
    """Run esp32_bridge directly in the terminal with zero ROS 2 dependency."""
    args = _build_standalone_argparser().parse_args(argv)
    bridge = Esp32SerialBridge(
        config_dir=args.config_dir,
        port=args.port,
        baud_rate=args.baud,
    )

    print(
        f'[esp32_bridge standalone] port={bridge.port} baud={bridge.baud_rate} '
        f'rx={bridge.schema.frame_format}({bridge.schema.payload_size}B) '
        f'tx={bridge.cmd_schema.frame_format}({bridge.cmd_schema.payload_size}B)',
        flush=True,
    )

    raw_cb = (lambda b: print(f'[RAW {len(b)}B] {b.hex(" ")}', flush=True)) if args.raw else None
    keepalive_period = 1.0 / max(bridge.keepalive_hz, 1.0)
    cmd_flags = CMD_FLAG_BRAKE if args.brake else 0

    active_cmd: Optional[Tuple[float, float, int]] = None
    if args.cmd is not None:
        active_cmd = (args.cmd[0], args.cmd[1], cmd_flags)

    show_telemetry = True
    default_duty = abs(clamp_duty(args.duty))
    if args.interactive:
        _print_interactive_help(default_duty)

    start_t = time.monotonic()
    last_tx_t = 0.0
    was_open = False
    seq = 0

    try:
        while True:
            now = time.monotonic()

            if not bridge.is_open():
                if bridge.open():
                    was_open = True
                    print(f'[esp32_bridge] Connected to {bridge.port}', flush=True)
                else:
                    if was_open:
                        was_open = False
                        print(
                            f'[esp32_bridge] Disconnected from {bridge.port}; retrying...',
                            flush=True,
                        )
                    time.sleep(0.05)
                    continue
            elif not was_open:
                was_open = True
                print(f'[esp32_bridge] Connected to {bridge.port}', flush=True)

            # Interactive stdin polling (non-blocking)
            if args.interactive and select.select([sys.stdin], [], [], 0.0)[0]:
                line = sys.stdin.readline()
                if not line:
                    break
                cmd_str = line.strip()
                if cmd_str in ('q', 'Q', 'quit', 'exit'):
                    break
                if cmd_str in ('h', 'H', '?'):
                    _print_interactive_help(default_duty)
                elif cmd_str in ('s', 'S'):
                    show_telemetry = not show_telemetry
                    print(f'[STREAM] Telemetry printout: {"ON" if show_telemetry else "OFF"}', flush=True)
                elif cmd_str in ('', '0'):
                    active_cmd = None
                    bridge.send_estop()
                    print('[TX] E-STOP (0.00, 0.00)', flush=True)
                elif cmd_str[0] in ('m', 'M'):
                    tokens = cmd_str[1:].split()
                    if len(tokens) == 2:
                        try:
                            l_d = clamp_duty(float(tokens[0]))
                            r_d = clamp_duty(float(tokens[1]))
                            active_cmd = (l_d, r_d, cmd_flags)
                            last_tx_t = 0.0
                            print(f'[TX] CUSTOM L={l_d:.2f} R={r_d:.2f}', flush=True)
                        except ValueError:
                            print('[ERR] Usage: m <left_duty> <right_duty>', flush=True)
                    else:
                        print('[ERR] Usage: m <left_duty> <right_duty>', flush=True)
                elif cmd_str in ('w', 'W'):
                    active_cmd = (default_duty, default_duty, cmd_flags)
                    last_tx_t = 0.0
                    print(f'[TX] FORWARD L={default_duty:.2f} R={default_duty:.2f}', flush=True)
                elif cmd_str in ('x', 'X'):
                    active_cmd = (-default_duty, -default_duty, cmd_flags)
                    last_tx_t = 0.0
                    print(f'[TX] REVERSE L={-default_duty:.2f} R={-default_duty:.2f}', flush=True)
                elif cmd_str in ('a', 'A'):
                    active_cmd = (-default_duty, default_duty, cmd_flags)
                    last_tx_t = 0.0
                    print(f'[TX] SPIN LEFT L={-default_duty:.2f} R={default_duty:.2f}', flush=True)
                elif cmd_str in ('d', 'D'):
                    active_cmd = (default_duty, -default_duty, cmd_flags)
                    last_tx_t = 0.0
                    print(f'[TX] SPIN RIGHT L={default_duty:.2f} R={-default_duty:.2f}', flush=True)
                elif cmd_str in ('l', 'L'):
                    active_cmd = (default_duty, 0.0, cmd_flags)
                    last_tx_t = 0.0
                    print(f'[TX] LEFT ONLY L={default_duty:.2f} R=0.00', flush=True)
                elif cmd_str in ('k', 'K'):
                    active_cmd = (0.0, default_duty, cmd_flags)
                    last_tx_t = 0.0
                    print(f'[TX] RIGHT ONLY L=0.00 R={default_duty:.2f}', flush=True)
                else:
                    print(f"[ERR] Unknown command '{cmd_str}'. Type 'h' for help.", flush=True)

            # Periodic motor command keepalive (satisfies ESP32 500 ms watchdog)
            if active_cmd is not None and (now - last_tx_t >= keepalive_period):
                bridge.send_motor_cmd(active_cmd[0], active_cmd[1], active_cmd[2])
                last_tx_t = now

            # Check timed --cmd duration
            if args.cmd is not None and args.duration > 0.0 and (now - start_t >= args.duration):
                print(f'[TX] Duration {args.duration:.2f}s reached -> sending E-STOP', flush=True)
                break

            # Poll incoming telemetry frames
            for fields in bridge.poll_frames(raw_callback=raw_cb):
                seq += 1
                if show_telemetry:
                    if args.as_json:
                        payload = {
                            'stamp_ns': time.time_ns(),
                            'seq': seq,
                            'fields': fields,
                        }
                        print(json.dumps(payload, separators=(',', ':')), flush=True)
                    else:
                        print(_format_telemetry_line(seq, fields), flush=True)
                if args.count > 0 and seq >= args.count:
                    return 0

            time.sleep(0.005)
    except KeyboardInterrupt:
        pass
    finally:
        if bridge.is_open() and (active_cmd is not None or args.cmd is not None or args.interactive):
            bridge.send_estop()
        bridge.close()
        elapsed = max(time.monotonic() - start_t, 1e-6)
        hz = bridge.parser.rx_ok / elapsed
        print(
            f'\n[esp32_bridge stats] rx_ok={bridge.parser.rx_ok} ({hz:.1f} Hz) '
            f'bad_ver={bridge.parser.rx_bad_version} bad_len={bridge.parser.rx_bad_length} '
            f'tx_ok={bridge.tx_ok}',
            flush=True,
        )
    return 0


_STANDALONE_FLAGS = (
    '--standalone',
    '--interactive',
    '--cmd',
    '--port',
    '--baud',
    '--json',
    '--count',
    '--raw',
    '--duration',
    '--brake',
    '--duty',
    '--config-dir',
    '-h',
    '--help',
)


def _wants_standalone(cli_args: List[str]) -> bool:
    for arg in cli_args:
        flag = arg.split('=', 1)[0]
        if flag in _STANDALONE_FLAGS:
            return True
    return False


def main(args=None):
    cli_args = sys.argv[1:] if args is None else list(args)
    if (not _HAS_ROS2) or _wants_standalone(cli_args):
        raise SystemExit(run_standalone(cli_args))

    rclpy.init(args=args)
    node = Esp32BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
