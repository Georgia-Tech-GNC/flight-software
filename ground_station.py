#!/usr/bin/env python3
"""Read rocket telemetry and send commands over a serial radio link.

The packet framing in this file mirrors core/src/packet_encode.c. Packets begin
with 0x00, contain no other literal zero bytes, and end once the encoded payload
length has been received. Bytes outside a framed packet are ignored.
"""

from __future__ import annotations

import argparse
import json
import struct
import sys
import threading
from dataclasses import asdict, dataclass
from typing import Iterable


COMMAND_MSG_ID = 1
COMMAND_ACK_MSG_ID = 2
ROCKETSTATE_MSG_ID = 10

PING_ROCKET_COMMAND_ID = 1

ROCKETSTATE_STRUCT = struct.Struct("<QffBBBq")
ROCKETSTATE_SIZE = ROCKETSTATE_STRUCT.size

MAX_PAYLOAD_SIZE = 252
MAX_PACKET_SIZE = MAX_PAYLOAD_SIZE + 5

STATE_NAMES = {
    0: "GROUND",
    1: "ARMED",
    2: "ASCENT",
    3: "PYRO",
    4: "LANDED",
    5: "EMERGENCY_STOP",
}


class PacketError(ValueError):
    """Raised when a framed packet is malformed or fails its CRC check."""


@dataclass(frozen=True)
class Packet:
    message_id: int
    payload: bytes


@dataclass(frozen=True)
class RocketState:
    time_since_launch: int
    altitude: float
    vertical_body_accel: float
    pyro_status_1: int
    pyro_status_2: int
    state: int
    timestamp: int

    def to_dict(self) -> dict[str, int | float | str]:
        result = asdict(self)
        result["type"] = "RocketState"
        result["state_name"] = STATE_NAMES.get(self.state, "UNKNOWN")
        return result


@dataclass(frozen=True)
class CommandAck:
    command_id: int
    command_counter: int

    def to_dict(self) -> dict[str, int | str]:
        return {
            "type": "CommandAck",
            "command_id": self.command_id,
            "command_counter": self.command_counter,
        }


def crc8(data: bytes | bytearray) -> int:
    """Return the CRC-8 used by core/src/crc_hash.c (polynomial 0xE7)."""
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ 0xE7) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def generate_packet(payload: bytes, message_id: int) -> bytes:
    """Mirror generate_packet() from core/src/packet_encode.c."""
    if not 1 <= message_id <= 0xFF:
        raise ValueError("message_id must be between 1 and 255")
    if len(payload) > MAX_PAYLOAD_SIZE:
        raise ValueError(f"payload cannot exceed {MAX_PAYLOAD_SIZE} bytes")

    payload_size = len(payload)
    packet = bytearray(payload_size + 5)
    packet[0] = 0
    packet[1] = message_id
    packet[3] = payload_size
    packet[4 : 4 + payload_size] = payload

    # cobs_encode(packet + 2, payload_size + 2), expressed using packet indexes.
    last_stuffed_byte = 2
    packet[2] = payload_size + 2
    for index in range(3, payload_size + 4):
        if packet[index] == 0:
            packet[last_stuffed_byte] = index - last_stuffed_byte
            last_stuffed_byte = index
            packet[index] = payload_size + 4 - index

    checksum = crc8(packet[: payload_size + 4])
    if checksum == 0:
        # The firmware sends 1 and leaves the final COBS link pointing at the
        # checksum. verify_packet() restores the checksum to zero on receipt.
        packet[-1] = 1
    else:
        packet[-1] = checksum
        packet[last_stuffed_byte] += 1

    return bytes(packet)


def decode_packet(encoded_packet: bytes) -> Packet:
    """Verify and decode one complete packet, including its leading zero."""
    if len(encoded_packet) < 5:
        raise PacketError("packet is shorter than the five-byte overhead")
    if len(encoded_packet) > MAX_PACKET_SIZE:
        raise PacketError("packet is too large")
    if encoded_packet[0] != 0:
        raise PacketError("packet does not start with zero")
    if encoded_packet[1] == 0:
        raise PacketError("message ID cannot be zero")

    expected_size = 5 if encoded_packet[2] == 1 else encoded_packet[3] + 5
    if len(encoded_packet) != expected_size:
        raise PacketError(
            f"encoded length is {len(encoded_packet)}, expected {expected_size}"
        )

    packet = bytearray(encoded_packet)

    # Mirror verify_packet(). This both prepares the encoded checksum for CRC
    # verification and adjusts the final COBS link for extract_packet().
    next_cobs_byte = 2
    while next_cobs_byte < len(packet):
        increment = packet[next_cobs_byte]
        if increment == 0:
            raise PacketError("invalid zero COBS link")
        if next_cobs_byte + increment == len(packet) - 1:
            packet[-1] = 0
            break
        if next_cobs_byte + increment >= len(packet):
            packet[next_cobs_byte] -= 1
        next_cobs_byte += increment

    if crc8(packet) != 0:
        raise PacketError("CRC check failed")

    # Mirror extract_packet().
    next_cobs_byte = 2
    while next_cobs_byte < len(packet) - 1:
        increment = packet[next_cobs_byte]
        if increment == 0:
            raise PacketError("invalid zero COBS link")
        packet[next_cobs_byte] = 0
        next_cobs_byte += increment
        if next_cobs_byte > len(packet) - 1:
            raise PacketError("COBS link extends beyond the packet")

    payload_size = packet[3]
    payload = bytes(packet[4:-1])
    if len(payload) != payload_size:
        raise PacketError(
            f"decoded payload is {len(payload)} bytes, expected {payload_size}"
        )

    return Packet(message_id=packet[1], payload=payload)


class PacketStreamParser:
    """Extract embedded packets from an arbitrary stream of radio bytes."""

    def __init__(self) -> None:
        self._buffer: bytearray | None = None
        self._expected_size: int | None = None

    def feed(self, data: bytes) -> Iterable[bytes]:
        for value in data:
            if value == 0:
                # A zero always starts a new packet. It also resynchronizes a
                # partial/corrupt packet without consuming unrelated bytes.
                self._buffer = bytearray((0,))
                self._expected_size = None
                continue

            if self._buffer is None:
                continue

            self._buffer.append(value)

            if len(self._buffer) == 4:
                self._expected_size = (
                    5 if self._buffer[2] == 1 else self._buffer[3] + 5
                )
                if not 5 <= self._expected_size <= MAX_PACKET_SIZE:
                    self._buffer = None
                    self._expected_size = None
                    continue

            if self._expected_size is not None and len(self._buffer) == self._expected_size:
                yield bytes(self._buffer)
                # Ignore all following radio bytes until the next zero.
                self._buffer = None
                self._expected_size = None


def decode_rocket_state(payload: bytes) -> RocketState:
    if len(payload) != ROCKETSTATE_SIZE:
        raise PacketError(
            f"RocketState payload is {len(payload)} bytes, expected {ROCKETSTATE_SIZE}"
        )
    return RocketState(*ROCKETSTATE_STRUCT.unpack(payload))


def decode_command_ack(payload: bytes) -> CommandAck:
    if len(payload) != 2:
        raise PacketError(f"command ACK payload is {len(payload)} bytes, expected 2")
    return CommandAck(command_id=payload[0], command_counter=payload[1])


def generate_ping_packet(command_counter: int) -> bytes:
    if not 0 <= command_counter <= 0xFF:
        raise ValueError("command counter must be between 0 and 255")
    payload = bytes((PING_ROCKET_COMMAND_ID, command_counter))
    x = generate_packet(payload, COMMAND_MSG_ID)
    print(x.hex(" "))
    return x


class PingSender:
    def __init__(self, serial_port: object, initial_counter: int = 0) -> None:
        self._serial_port = serial_port
        self._counter = initial_counter
        self._lock = threading.Lock()

    def send(self) -> None:
        with self._lock:
            counter = self._counter
            packet = generate_ping_packet(counter)
            self._serial_port.write(packet)  # type: ignore[attr-defined]
            self._serial_port.flush()  # type: ignore[attr-defined]
            self._counter = (counter + 1) & 0xFF
        print(f"sent ping (counter={counter})", file=sys.stderr)


def _interactive_input(sender: PingSender, stop_event: threading.Event) -> None:
    print("Type 'ping' (or press Enter) to send a ping; type 'quit' to exit.", file=sys.stderr)
    for line in sys.stdin:
        command = line.strip().lower()
        if command in ("", "p", "ping"):
            sender.send()
        elif command in ("q", "quit", "exit"):
            stop_event.set()
            return
        else:
            print(f"unknown command: {command}", file=sys.stderr)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Read RocketState telemetry and send ping commands over serial."
    )
    parser.add_argument("port", help="serial port path, for example /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200, help="baud rate (default: 115200)")
    parser.add_argument(
        "--ping",
        action="store_true",
        help="send one ping immediately after opening the port",
    )
    parser.add_argument(
        "--counter",
        type=int,
        default=0,
        choices=range(256),
        metavar="0..255",
        help="initial ping command counter (default: 0)",
    )
    parser.add_argument(
        "--no-input",
        action="store_true",
        help="disable interactive ping/quit commands on stdin",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="report malformed and unsupported packets to stderr",
    )
    parser.add_argument(
        "--raw",
        action="store_true",
        help="print every received byte as hexadecimal to stderr before parsing",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    try:
        import serial
    except ImportError:
        print("pyserial is required; install the project dependencies first", file=sys.stderr)
        return 2

    try:
        radio = serial.Serial(args.port, args.baud, timeout=0.1)
    except serial.SerialException as error:
        print(f"could not open {args.port}: {error}", file=sys.stderr)
        return 2

    parser = PacketStreamParser()
    stop_event = threading.Event()
    sender = PingSender(radio, args.counter)

    if args.ping:
        sender.send()

    if not args.no_input and sys.stdin.isatty():
        threading.Thread(
            target=_interactive_input,
            args=(sender, stop_event),
            daemon=True,
        ).start()

    print(f"listening on {args.port} at {args.baud} baud", file=sys.stderr)

    try:
        while not stop_event.is_set():
            try:
                incoming = radio.read(256)
            except serial.SerialException as error:
                print(f"serial read failed: {error}", file=sys.stderr)
                return 1

            if args.raw and incoming:
                for value in incoming:
                    print(f"RX: {value:02X}", file=sys.stderr, flush=True)

            for encoded_packet in parser.feed(incoming):
                try:
                    packet = decode_packet(encoded_packet)
                    if packet.message_id == ROCKETSTATE_MSG_ID:
                        message = decode_rocket_state(packet.payload)
                    elif packet.message_id == COMMAND_ACK_MSG_ID:
                        message = decode_command_ack(packet.payload)
                    else:
                        if args.verbose:
                            print(
                                f"ignored message ID {packet.message_id}",
                                file=sys.stderr,
                            )
                        continue
                except PacketError as error:
                    if args.verbose:
                        print(f"ignored invalid packet: {error}", file=sys.stderr)
                    continue

                print(json.dumps(message.to_dict()), flush=True)
    except KeyboardInterrupt:
        return 0
    finally:
        radio.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
