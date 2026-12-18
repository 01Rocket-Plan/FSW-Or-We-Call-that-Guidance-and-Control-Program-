"""Unit tests for ground-side UDP uplink abort retry-until-ACK client.

Uses obviously-fake TEST PSK only (never real keys).
"""

from __future__ import annotations

import hmac
import pathlib
import socket
import sys
import threading
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

import uplink_abort_client as uac  # noqa: E402

TEST_PSK = bytes(
    [
        0x54, 0x45, 0x53, 0x54, 0x2D, 0x50, 0x53, 0x4B,
        0x2D, 0x46, 0x41, 0x4B, 0x45, 0x2D, 0x30, 0x31,
        0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
        0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F,
    ]
)


class MockFlightResponder:
    """Loopback UDP responder mirroring flight UplinkPipelineCore behavior."""

    def __init__(
        self,
        *,
        psk: bytes,
        vehicle_id: int = uac.FrameSource.DS,
        drop_uplinks: int = 0,
        drop_acks: int = 0,
        send_noise_tlm_before_ack: bool = False,
    ) -> None:
        self.psk = psk
        self.vehicle_id = vehicle_id
        self.drop_uplinks = drop_uplinks
        self.drop_acks = drop_acks
        self.send_noise_tlm_before_ack = send_noise_tlm_before_ack

        self.last_cmd_counter = 0
        self.abort_latched = False
        self.abort_exec_count = 0
        self.abort_retry_count = 0
        self.auth_fail_count = 0
        self.replay_count = 0
        self.acks_sent = 0
        self.rx_count = 0

        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind(("127.0.0.1", 0))
        self._sock.settimeout(0.05)
        self.port = self._sock.getsockname()[1]
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._sock.close()

    def _run(self) -> None:
        ack_seq = 0
        while not self._stop.is_set():
            try:
                data, addr = self._sock.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                break

            self.rx_count += 1
            if self.drop_uplinks > 0:
                self.drop_uplinks -= 1
                continue

            pf = uac.parse_frame(data)
            if pf is None or pf.frame_type != uac.FrameType.CMD:
                continue
            cmd = uac.decode_cmd_payload(pf.payload)
            if cmd is None or cmd.cmd_counter != pf.seq or cmd.vehicle_id != self.vehicle_id:
                continue
            if cmd.cmd_counter <= self.last_cmd_counter:
                self.replay_count += 1
                continue

            expected_tag = uac.sign_command(
                psk=self.psk,
                vehicle_id=cmd.vehicle_id,
                cmd_counter=cmd.cmd_counter,
                opcode=cmd.opcode,
                args=cmd.args,
            )
            if not hmac.compare_digest(expected_tag, cmd.auth_tag):
                self.auth_fail_count += 1
                continue

            self.last_cmd_counter = cmd.cmd_counter
            if cmd.opcode == uac.PROVISIONAL_ABORT_OPCODE:
                if not self.abort_latched:
                    self.abort_latched = True
                    self.abort_exec_count += 1
                    ack_status = uac.AckStatus.OK
                else:
                    self.abort_retry_count += 1
                    ack_status = uac.AckStatus.OK_ALREADY_ABORTED
            else:
                ack_status = uac.AckStatus.OK

            if self.drop_acks > 0:
                self.drop_acks -= 1
                continue

            if self.send_noise_tlm_before_ack:
                noise = uac.build_frame(
                    frame_type=uac.FrameType.TLM,
                    source=self.vehicle_id,
                    apid=0x011,
                    seq=99,
                    payload=b"\x00" * 18,
                )
                self._sock.sendto(noise, addr)

            ack_seq += 1
            ack_payload = uac.encode_ack_payload(
                uac.AckPayload(
                    acked_seq=cmd.cmd_counter,
                    opcode=cmd.opcode,
                    status=ack_status,
                    flags=uac.ACK_FLAG_ABORT_LATCHED if self.abort_latched else 0,
                    vehicle_id=self.vehicle_id,
                )
            )
            ack_frame = uac.build_frame(
                frame_type=uac.FrameType.ACK,
                source=self.vehicle_id,
                apid=uac.PROVISIONAL_APID_ACK,
                seq=ack_seq,
                payload=ack_payload,
            )
            self._sock.sendto(ack_frame, addr)
            self.acks_sent += 1


class TestUplinkAbortClient(unittest.TestCase):
    def test_immediate_ack(self) -> None:
        srv = MockFlightResponder(psk=TEST_PSK)
        srv.start()
        try:
            with uac.UplinkAbortClient(
                peer_host="127.0.0.1",
                peer_port=srv.port,
                psk=TEST_PSK,
                retry_interval_s=0.05,
                max_attempts=5,
            ) as cli:
                res = cli.send_abort_until_ack()
                self.assertTrue(res.acked)
                self.assertEqual(res.attempts, 1)
                self.assertIsNotNone(res.ack)
                assert res.ack is not None
                self.assertEqual(res.ack.status, uac.AckStatus.OK)
                self.assertEqual(res.ack.acked_seq, 1)
                self.assertTrue(res.ack.abort_latched)
                self.assertEqual(srv.abort_exec_count, 1)
        finally:
            srv.stop()

    def test_dropped_uplinks_then_ack(self) -> None:
        srv = MockFlightResponder(psk=TEST_PSK, drop_uplinks=2)
        srv.start()
        try:
            with uac.UplinkAbortClient(
                peer_host="127.0.0.1",
                peer_port=srv.port,
                psk=TEST_PSK,
                retry_interval_s=0.04,
                max_attempts=5,
            ) as cli:
                res = cli.send_abort_until_ack()
                self.assertTrue(res.acked)
                self.assertEqual(res.attempts, 3)
                assert res.ack is not None
                self.assertEqual(res.ack.status, uac.AckStatus.OK)
                self.assertEqual(res.ack.acked_seq, 3)
                self.assertEqual(srv.abort_exec_count, 1)
        finally:
            srv.stop()

    def test_dropped_ack_then_idempotent_retry_succeeds(self) -> None:
        srv = MockFlightResponder(psk=TEST_PSK, drop_acks=1)
        srv.start()
        try:
            with uac.UplinkAbortClient(
                peer_host="127.0.0.1",
                peer_port=srv.port,
                psk=TEST_PSK,
                retry_interval_s=0.04,
                max_attempts=5,
            ) as cli:
                res = cli.send_abort_until_ack()
                self.assertTrue(res.acked)
                self.assertEqual(res.attempts, 2)
                assert res.ack is not None
                self.assertEqual(res.ack.status, uac.AckStatus.OK_ALREADY_ABORTED)
                self.assertEqual(res.ack.acked_seq, 2)
                self.assertTrue(res.ack.abort_latched)
                # Abort executed exactly once even though two signed uplinks arrived!
                self.assertEqual(srv.abort_exec_count, 1)
                self.assertEqual(srv.abort_retry_count, 1)
        finally:
            srv.stop()

    def test_bad_hmac_rejected_no_ack_no_abort(self) -> None:
        wrong_psk = bytearray(TEST_PSK)
        wrong_psk[0] ^= 0xFF
        srv = MockFlightResponder(psk=TEST_PSK)
        srv.start()
        try:
            with uac.UplinkAbortClient(
                peer_host="127.0.0.1",
                peer_port=srv.port,
                psk=bytes(wrong_psk),
                retry_interval_s=0.03,
                max_attempts=3,
            ) as cli:
                res = cli.send_abort_until_ack()
                self.assertFalse(res.acked)
                self.assertEqual(res.attempts, 3)
                self.assertIsNone(res.ack)
                self.assertFalse(srv.abort_latched)
                self.assertEqual(srv.abort_exec_count, 0)
                self.assertEqual(srv.acks_sent, 0)
                self.assertEqual(srv.auth_fail_count, 3)
                self.assertEqual(srv.last_cmd_counter, 0)
        finally:
            srv.stop()

    def test_replay_rejected_no_ack_no_abort(self) -> None:
        srv = MockFlightResponder(psk=TEST_PSK)
        srv.start()
        try:
            # First valid abort advances flight counter to 5
            with uac.UplinkAbortClient(
                peer_host="127.0.0.1",
                peer_port=srv.port,
                psk=TEST_PSK,
                initial_cmd_counter=4,
                retry_interval_s=0.04,
                max_attempts=2,
            ) as cli1:
                res1 = cli1.send_abort_until_ack()
                self.assertTrue(res1.acked)
                self.assertEqual(srv.last_cmd_counter, 5)

            # Second client starting at counter 1..3 is strictly <= 5 -> replay!
            with uac.UplinkAbortClient(
                peer_host="127.0.0.1",
                peer_port=srv.port,
                psk=TEST_PSK,
                initial_cmd_counter=0,
                retry_interval_s=0.03,
                max_attempts=3,
            ) as cli2:
                res2 = cli2.send_abort_until_ack()
                self.assertFalse(res2.acked)
                self.assertEqual(srv.replay_count, 3)
                self.assertEqual(srv.acks_sent, 1)
                self.assertEqual(srv.abort_exec_count, 1)
        finally:
            srv.stop()

    def test_max_retry_timeout_dead_link(self) -> None:
        # Bind an unused port and close it immediately so no responder replies
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", 0))
        dead_port = s.getsockname()[1]
        s.close()
        with uac.UplinkAbortClient(
            peer_host="127.0.0.1",
            peer_port=dead_port,
            psk=TEST_PSK,
            retry_interval_s=0.02,
            max_attempts=3,
        ) as cli:
            res = cli.send_abort_until_ack()
            self.assertFalse(res.acked)
            self.assertEqual(res.attempts, 3)
            self.assertEqual(res.sent_counters, (1, 2, 3))

    def test_ignores_interleaved_tlm_frames_until_ack(self) -> None:
        srv = MockFlightResponder(psk=TEST_PSK, send_noise_tlm_before_ack=True)
        srv.start()
        try:
            with uac.UplinkAbortClient(
                peer_host="127.0.0.1",
                peer_port=srv.port,
                psk=TEST_PSK,
                retry_interval_s=0.05,
                max_attempts=3,
            ) as cli:
                res = cli.send_abort_until_ack()
                self.assertTrue(res.acked)
                self.assertEqual(res.attempts, 1)
        finally:
            srv.stop()

    def test_load_psk_from_hex_file(self) -> None:
        import tempfile
        with tempfile.TemporaryDirectory() as td:
            p = pathlib.Path(td) / "test_key.hex"
            p.write_text(TEST_PSK.hex() + "\n", encoding="utf-8")
            loaded = uac.load_psk_from_hex_file(p)
            self.assertEqual(loaded, TEST_PSK)

            bad = pathlib.Path(td) / "empty.hex"
            bad.write_text("", encoding="utf-8")
            with self.assertRaises(ValueError):
                uac.load_psk_from_hex_file(bad)

    def test_wire_frame_size_and_roundtrip(self) -> None:
        frame = uac.build_signed_cmd_frame(
            psk=TEST_PSK,
            cmd_counter=1,
            opcode=uac.PROVISIONAL_ABORT_OPCODE,
            vehicle_id=uac.FrameSource.DS,
            t_s=12.5,
        )
        # 30 B Framer overhead + 10 B CMD header + 32 B HMAC = 72 B (matches C++ UplinkPipelineHostTest)
        self.assertEqual(len(frame), 72)
        pf = uac.parse_frame(frame)
        self.assertIsNotNone(pf)
        assert pf is not None
        self.assertEqual(pf.frame_type, uac.FrameType.CMD)
        self.assertEqual(pf.source, uac.FrameSource.GROUND)
        self.assertEqual(pf.apid, uac.PROVISIONAL_APID_CMD)
        self.assertEqual(pf.seq, 1)
        cmd = uac.decode_cmd_payload(pf.payload)
        self.assertIsNotNone(cmd)
        assert cmd is not None
        self.assertEqual(cmd.cmd_counter, 1)
        self.assertEqual(cmd.opcode, uac.PROVISIONAL_ABORT_OPCODE)
        self.assertEqual(len(cmd.auth_tag), 32)


if __name__ == "__main__":
    unittest.main()
