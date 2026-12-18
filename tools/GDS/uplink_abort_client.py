"""Ground-side authenticated uplink & abort retry-until-ACK UDP client.

Wire-compatible with flight C++:
- Components/Wireless/Framer/FramerCore.{hpp,cpp}
- Components/Wireless/UplinkAuth/UplinkAuthCore.{hpp,cpp}
- Components/Wireless/UplinkAuth/UplinkPacketCodec.hpp

Security:
- Never hardcode real flight keys. Inject PSK bytes or load from a local hex
  file outside the repo (see docs/key-handling.md).
"""

from __future__ import annotations

import dataclasses
import enum
import hashlib
import hmac
import pathlib
import socket
import struct
import time
import zlib
from typing import Optional, Tuple

FRAMER_SYNC = 0xDEADBEEF
FRAMER_HEADER_BYTES = 26
FRAMER_TRAILER_CRC = 4

DOMAIN_TAG = b"01RP-UPL-v1"
HMAC_TAG_BYTES = 32

# Provisional constants — 待 Edward 定 (aligned with OpcodeAuthTable.hpp / UplinkPacketCodec.hpp)
PROVISIONAL_ABORT_OPCODE = 0x0001
PROVISIONAL_APID_CMD = 0x004
PROVISIONAL_APID_ACK = 0x005


class FrameType(enum.IntEnum):
    TLM = 0x01
    EVT = 0x02
    FILE = 0x03
    CMD = 0x04
    ACK = 0x05


class FrameSource(enum.IntEnum):
    DS = 0x01
    US = 0x02
    GROUND = 0x10


class AckStatus(enum.IntEnum):
    OK = 0
    OK_ALREADY_ABORTED = 1


ACK_FLAG_ABORT_LATCHED = 0x01


@dataclasses.dataclass(frozen=True)
class ParsedFrame:
    frame_type: int
    source: int
    apid: int
    seq: int
    boot_count: int
    t_s: float
    valid: bool
    payload: bytes


@dataclasses.dataclass(frozen=True)
class DecodedCmd:
    cmd_counter: int
    opcode: int
    vehicle_id: int
    args: bytes
    auth_tag: bytes


@dataclasses.dataclass(frozen=True)
class AckPayload:
    acked_seq: int
    opcode: int
    status: AckStatus
    flags: int
    vehicle_id: int

    @property
    def abort_latched(self) -> bool:
        return (self.flags & ACK_FLAG_ABORT_LATCHED) != 0


@dataclasses.dataclass(frozen=True)
class RetryResult:
    acked: bool
    attempts: int
    ack: Optional[AckPayload]
    matched_seq: Optional[int]
    sent_counters: Tuple[int, ...]


def load_psk_from_hex_file(path: pathlib.Path | str) -> bytes:
    """Load a hex-encoded PSK (e.g. 64 hex chars = 32 B) from a local file."""
    raw = pathlib.Path(path).read_text(encoding="utf-8").strip()
    psk = bytes.fromhex(raw)
    if len(psk) == 0 or len(psk) > 64:
        raise ValueError(f"Invalid PSK length: {len(psk)} bytes (expected 1..64)")
    return psk


def crc32_wire(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def build_frame(
    *,
    frame_type: int,
    source: int,
    apid: int,
    seq: int,
    payload: bytes,
    boot_count: int = 0,
    t_s: float = 0.0,
    valid: bool = True,
) -> bytes:
    if (apid & 0xF800) != 0:
        raise ValueError(f"APID exceeds 11 bits: 0x{apid:x}")
    header_after_sync = struct.pack(
        ">IBBHIBdB",
        len(payload),
        frame_type & 0x1F,
        source & 0xFF,
        apid & 0x07FF,
        seq & 0xFFFFFFFF,
        boot_count & 0xFF,
        float(t_s),
        1 if valid else 0,
    )
    body = header_after_sync + payload
    crc = crc32_wire(body)
    return struct.pack(">I", FRAMER_SYNC) + body + struct.pack(">I", crc)


def parse_frame(data: bytes) -> Optional[ParsedFrame]:
    if len(data) < FRAMER_HEADER_BYTES + FRAMER_TRAILER_CRC:
        return None
    sync, payload_len, ver_type, source, apid, seq, boot_count, t_s, valid_b = struct.unpack(
        ">IIBBHIBdB", data[:FRAMER_HEADER_BYTES]
    )
    if sync != FRAMER_SYNC:
        return None
    if len(data) != FRAMER_HEADER_BYTES + payload_len + FRAMER_TRAILER_CRC:
        return None
    if (ver_type & 0xE0) != 0:
        return None
    if (apid & 0xF800) != 0:
        return None
    wire_crc = struct.unpack(">I", data[-FRAMER_TRAILER_CRC:])[0]
    calc_crc = crc32_wire(data[4:-FRAMER_TRAILER_CRC])
    if wire_crc != calc_crc:
        return None
    payload = data[FRAMER_HEADER_BYTES : FRAMER_HEADER_BYTES + payload_len]
    return ParsedFrame(
        frame_type=ver_type & 0x1F,
        source=source,
        apid=apid,
        seq=seq,
        boot_count=boot_count,
        t_s=t_s,
        valid=(valid_b != 0),
        payload=payload,
    )


def build_mac_message(
    *, vehicle_id: int, cmd_counter: int, opcode: int, args: bytes
) -> bytes:
    return (
        DOMAIN_TAG
        + struct.pack(">BIHH", vehicle_id & 0xFF, cmd_counter & 0xFFFFFFFF, opcode & 0xFFFF, len(args))
        + args
    )


def sign_command(
    *, psk: bytes, vehicle_id: int, cmd_counter: int, opcode: int, args: bytes = b""
) -> bytes:
    msg = build_mac_message(
        vehicle_id=vehicle_id, cmd_counter=cmd_counter, opcode=opcode, args=args
    )
    return hmac.new(psk, msg, hashlib.sha256).digest()


def encode_cmd_payload(
    *, cmd_counter: int, opcode: int, vehicle_id: int, args: bytes, auth_tag: bytes
) -> bytes:
    return (
        struct.pack(
            ">IHBBH",
            cmd_counter & 0xFFFFFFFF,
            opcode & 0xFFFF,
            vehicle_id & 0xFF,
            len(auth_tag) & 0xFF,
            len(args) & 0xFFFF,
        )
        + args
        + auth_tag
    )


def decode_cmd_payload(payload: bytes) -> Optional[DecodedCmd]:
    if len(payload) < 10:
        return None
    cmd_counter, opcode, vehicle_id, tag_len, arg_len = struct.unpack(">IHBBH", payload[:10])
    if len(payload) != 10 + arg_len + tag_len:
        return None
    args = payload[10 : 10 + arg_len]
    auth_tag = payload[10 + arg_len : 10 + arg_len + tag_len]
    return DecodedCmd(
        cmd_counter=cmd_counter,
        opcode=opcode,
        vehicle_id=vehicle_id,
        args=args,
        auth_tag=auth_tag,
    )


def encode_ack_payload(ack: AckPayload) -> bytes:
    return struct.pack(
        ">IHBBB",
        ack.acked_seq & 0xFFFFFFFF,
        ack.opcode & 0xFFFF,
        int(ack.status) & 0xFF,
        ack.flags & 0xFF,
        ack.vehicle_id & 0xFF,
    )


def decode_ack_payload(payload: bytes) -> Optional[AckPayload]:
    if len(payload) != 9:
        return None
    acked_seq, opcode, status_raw, flags, vehicle_id = struct.unpack(">IHBBB", payload)
    try:
        status = AckStatus(status_raw)
    except ValueError:
        return None
    return AckPayload(
        acked_seq=acked_seq,
        opcode=opcode,
        status=status,
        flags=flags,
        vehicle_id=vehicle_id,
    )


def build_signed_cmd_frame(
    *,
    psk: Optional[bytes],
    cmd_counter: int,
    opcode: int,
    vehicle_id: int = FrameSource.DS,
    args: bytes = b"",
    sign: bool = True,
    apid: int = PROVISIONAL_APID_CMD,
    t_s: float = 0.0,
) -> bytes:
    if sign:
        if not psk:
            raise ValueError("PSK is required when sign=True")
        tag = sign_command(
            psk=psk,
            vehicle_id=vehicle_id,
            cmd_counter=cmd_counter,
            opcode=opcode,
            args=args,
        )
    else:
        tag = b""
    payload = encode_cmd_payload(
        cmd_counter=cmd_counter,
        opcode=opcode,
        vehicle_id=vehicle_id,
        args=args,
        auth_tag=tag,
    )
    return build_frame(
        frame_type=FrameType.CMD,
        source=FrameSource.GROUND,
        apid=apid,
        seq=cmd_counter,
        payload=payload,
        t_s=t_s,
        valid=True,
    )


class UplinkAbortClient:
    """Sends framed & signed uplink/abort commands over UDP and retries until ACK."""

    def __init__(
        self,
        *,
        peer_host: str,
        peer_port: int,
        psk: bytes,
        vehicle_id: int = FrameSource.DS,
        initial_cmd_counter: int = 0,
        retry_interval_s: float = 0.15,
        max_attempts: int = 10,
        local_bind_host: str = "0.0.0.0",
        local_bind_port: int = 0,
    ) -> None:
        if not psk:
            raise ValueError("PSK must be non-empty")
        if max_attempts < 1:
            raise ValueError("max_attempts must be >= 1")
        if retry_interval_s <= 0.0:
            raise ValueError("retry_interval_s must be > 0")
        self._peer = (peer_host, peer_port)
        self._psk = psk
        self._vehicle_id = int(vehicle_id)
        self._cmd_counter = int(initial_cmd_counter)
        self._retry_interval_s = float(retry_interval_s)
        self._max_attempts = int(max_attempts)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind((local_bind_host, local_bind_port))

    @property
    def cmd_counter(self) -> int:
        return self._cmd_counter

    @property
    def local_address(self) -> Tuple[str, int]:
        return self._sock.getsockname()

    def close(self) -> None:
        self._sock.close()

    def __enter__(self) -> "UplinkAbortClient":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def send_command_until_ack(
        self,
        *,
        opcode: int,
        args: bytes = b"",
        sign: bool = True,
    ) -> RetryResult:
        sent_counters: list[int] = []
        for attempt in range(1, self._max_attempts + 1):
            self._cmd_counter += 1
            seq = self._cmd_counter
            sent_counters.append(seq)
            frame = build_signed_cmd_frame(
                psk=self._psk,
                cmd_counter=seq,
                opcode=opcode,
                vehicle_id=self._vehicle_id,
                args=args,
                sign=sign,
                t_s=time.monotonic(),
            )
            self._sock.sendto(frame, self._peer)

            deadline = time.monotonic() + self._retry_interval_s
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    break
                self._sock.settimeout(remaining)
                try:
                    datagram, _ = self._sock.recvfrom(1024)
                except socket.timeout:
                    break
                pf = parse_frame(datagram)
                if pf is None or pf.frame_type != FrameType.ACK:
                    continue
                ack = decode_ack_payload(pf.payload)
                if ack is None:
                    continue
                if (
                    ack.opcode == opcode
                    and ack.vehicle_id == self._vehicle_id
                    and ack.acked_seq in sent_counters
                    and ack.status in (AckStatus.OK, AckStatus.OK_ALREADY_ABORTED)
                ):
                    return RetryResult(
                        acked=True,
                        attempts=attempt,
                        ack=ack,
                        matched_seq=ack.acked_seq,
                        sent_counters=tuple(sent_counters),
                    )
        return RetryResult(
            acked=False,
            attempts=self._max_attempts,
            ack=None,
            matched_seq=None,
            sent_counters=tuple(sent_counters),
        )

    def send_abort_until_ack(self) -> RetryResult:
        return self.send_command_until_ack(
            opcode=PROVISIONAL_ABORT_OPCODE, args=b"", sign=True
        )
