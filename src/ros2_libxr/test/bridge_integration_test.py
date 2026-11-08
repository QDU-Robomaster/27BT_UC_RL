#!/usr/bin/env python3
"""Isolated production bridge / PTY / ROS test; never opens a physical device."""
import importlib.util
import os
import pty
import resource
import struct
import subprocess
import sys
import time
import tty
from pathlib import Path

os.environ['ROS_DOMAIN_ID'] = '198'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from std_msgs.msg import Float64MultiArray, Float32, Int32, UInt8
from geometry_msgs.msg import Twist
from rm2027_interfaces.msg import (
    GameStatus, RobotStatus, SentryCommand, RobotInteraction, RefereeFrame, OutpostStatus)

root = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location(
    'fake', root/'src/ros2_libxr/scripts/fake_lower_machine.py')
fake = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fake)
exe = Path(sys.argv[1]) if len(sys.argv) > 1 else (
    root/'install/ros2_libxr/lib/ros2_libxr/ros2_libxr_node')

# A missing/obsolete automatic side selection must not silently choose a team.
resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
for own_team in ('', 'auto', 'green'):
    args = [str(exe), '--ros-args']
    if own_team:
        args += ['-p', 'own_team:=' + own_team]
    invalid = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             timeout=3, text=True)
    assert invalid.returncode != 0 and 'own_team must be explicitly set' in invalid.stdout

rclpy.init()
node = rclpy.create_node('bridge_integration_test')
games, summaries, statuses, interactions, raw_frames, folds = [], [], [], [], [], []
outposts = []
node.create_subscription(GameStatus, '/referee/game_status', games.append, 10)
node.create_subscription(Float64MultiArray, '/referee/summary', summaries.append, 10)
node.create_subscription(RobotStatus, '/referee/robot_status', statuses.append, 10)
node.create_subscription(RobotInteraction, "/referee/robot_interaction", interactions.append, 20)
node.create_subscription(RefereeFrame, "/referee/raw", raw_frames.append, 20)
node.create_subscription(Int32, "/gimbal_fold_state", folds.append, 10)
node.create_subscription(OutpostStatus, "/referee/outpost_status", outposts.append, 50)
foldpub = node.create_publisher(UInt8, "/gimbal_fold_cmd", 10)
velpub = node.create_publisher(Twist, '/cmd_vel', 10)
modepub = node.create_publisher(Int32, '/move_mode', 10)
spinpub = node.create_publisher(Float32, '/cmd_spin', 10)
cmdpub = node.create_publisher(SentryCommand, '/referee/sentry_command', 10)
parameter_client = AsyncParameterClient(node, '/ros2_libxr_bridge')


def check_team(own_team):
    master, slave = pty.openpty()
    tty.setraw(master)
    tty.setraw(slave)
    os.set_blocking(master, False)
    parser = fake.Parser()
    received = []
    proc = None

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
            try:
                data = os.read(master, 65536)
                if data:
                    received.extend(parser.feed(data))
            except BlockingIOError:
                pass

    def send(cmd, payload, bus=0):
        raw = fake.ref_frame(cmd, payload, 1)
        wire = struct.pack('<BBHI', bus, 1, len(raw), 10) + raw.ljust(128, b'\0')
        os.write(master, fake.pack('ref_frame', wire, 10000))

    def sentry_frames():
        bodies = []
        for name, payload, _ in received:
            if name != 'ref_tx':
                continue
            cmd, length, bus = struct.unpack_from('<HHB', payload)
            assert (cmd, length, bus) == (0x0301, 10, 0)
            body = payload[8:8 + length]
            subcmd, sender, receiver, bits = struct.unpack('<HHHI', body)
            assert subcmd == 0x0120 and receiver == 0x8080
            assert sender == (7 if own_team == 'red' else 107), 'sender must follow operator selection'
            bodies.append(bits)
        return bodies

    def outpost_payload(seq, mask=0x0F, r_hp=1100, r_status=1, b_hp=900,
                        b_status=4, age=20, version=1, reserved=0):
        return struct.pack('<BBHIHBHBH', version, mask, reserved, seq, r_hp,
                           r_status, b_hp, b_status, age)

    def outpost_validity(message):
        return (message.outpost_r_hp_valid, message.outpost_r_status_valid,
                message.outpost_b_hp_valid, message.outpost_b_status_valid)

    try:
        proc = subprocess.Popen([
            str(exe), '--ros-args', '-p', f'port:={os.ttyname(slave)}',
            '-p', f'own_team:={own_team}', '-p', 'referee_timeout_ms:=400',
            '-p', 'outpost_timeout_ms:=250',
            '-p', 'sentry_cmd_rate_hz:=10.0', '-p', 'sentry_cmd_hold_s:=0.2'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        spin(0.65)
        games.clear()
        summaries.clear()
        statuses.clear()
        assert proc.poll() is None
        assert parameter_client.wait_for_services(timeout_sec=1.0)
        change = parameter_client.set_parameters([
            Parameter('own_team', value='blue' if own_team == 'red' else 'red')])
        spin(0.1)
        assert change.done() and not change.result().results[0].successful, 'team is fixed for the run'
        spin(0.06)
        assert not summaries, 'no summary before receiving required referee sources'
        # Commands never synthesize an arrival acknowledgment.
        folds.clear()
        for command in (1, 2):
            foldpub.publish(UInt8(data=command))
            spin(0.06)
            assert any(name == 'fold_cmd' and payload == bytes([command])
                       for name, payload, _ in received)
        assert not folds, 'sending a fold command must not report completion'
        before = sum(name == 'fold_cmd' for name, _, _ in received)
        foldpub.publish(UInt8(data=255))
        spin(0.06)
        assert sum(name == 'fold_cmd' for name, _, _ in received) == before
        for state in (0, 1, 2, 3, 4, 255):
            wire = struct.pack('<fffBBHHI', 0.0, 0.0, 0.0, state, 0, 0, 0, 10)
            os.write(master, fake.pack('chassis_state', wire, 10000))
            spin(0.04)
            assert folds[-1].data == (state if state <= 4 else 0)
        # CustomControl is an independent bus=1 channel, not an ally-relative
        # FieldEvent control code. Both own_team runs retain the same R/B data.
        outposts.clear()
        for payload, bus in (
            (outpost_payload(50), 0),
            (outpost_payload(50)[:-1], 1),
            (outpost_payload(50) + b'\0', 1),
            (outpost_payload(50, version=2), 1),
            (outpost_payload(50, mask=0x1F), 1),
            (outpost_payload(50, reserved=1), 1),
            (outpost_payload(50, r_status=0), 1),
            (outpost_payload(50, b_status=5), 1),
        ):
            send(0x0311, payload, bus)
        spin(0.08)
        assert not outposts, 'bad custom control must not create a typed sample'
        send(0x0311, outpost_payload(0xFFFFFFFE), 1)
        spin(0.08)
        assert outposts
        m = outposts[-1]
        assert (m.sample_seq, m.outpost_r_hp, m.outpost_r_status,
                m.outpost_b_hp, m.outpost_b_status) == (0xFFFFFFFE, 1100, 1, 900, 4)
        assert outpost_validity(m) == (True, True, True, True)
        assert 20 <= m.source_age_ms < 200
        first_outpost_age = m.source_age_ms
        send(0x0311, outpost_payload(0xFFFFFFFE, r_hp=999, age=0), 1)
        send(0x0311, outpost_payload(0xFFFFFFFD, r_hp=888, age=0), 1)
        send(0x0311, outpost_payload(0x7FFFFFFE, r_hp=777, age=0), 1)
        send(0x0311, outpost_payload(0xFFFFFFFF, r_status=0, age=0), 1)
        spin(0.08)
        assert outposts[-1].sample_seq == 0xFFFFFFFE, 'malformed newer samples do not replace state'
        assert outposts[-1].outpost_r_hp == 1100
        assert outposts[-1].source_age_ms > first_outpost_age, 'duplicate must not refresh age'
        spin(0.14)
        for _ in range(2):
            send(0x0311, outpost_payload(0xFFFFFFFE, age=0), 1)
            spin(0.06)
        assert outposts[-1].source_age_ms > 250
        assert outpost_validity(outposts[-1]) == (False, False, False, False), (
            'old source stays stale despite repeated terminal delivery')
        send(0x0311, outpost_payload(0xFFFFFFFF, mask=0x03, r_status=2,
                                   b_status=255, age=0), 1)
        spin(0.08)
        assert outposts[-1].sample_seq == 0xFFFFFFFF
        assert outpost_validity(outposts[-1]) == (True, True, False, False)
        assert (outposts[-1].outpost_b_hp, outposts[-1].outpost_b_status) == (0, 0)
        send(0x0311, outpost_payload(0, mask=0x0C, r_status=255, b_status=3, age=0), 1)
        spin(0.08)
        assert outposts[-1].sample_seq == 0, 'sample sequence wraps modulo uint32'
        assert outpost_validity(outposts[-1]) == (False, False, True, True)
        assert outposts[-1].outpost_b_status == 3
        send(0x0311, outpost_payload(1, age=65535), 1)
        spin(0.08)
        assert outposts[-1].source_age_ms == 0xFFFFFFFF
        assert outpost_validity(outposts[-1]) == (False, False, False, False)
        send(0x0311, outpost_payload(2, age=300), 1)
        spin(0.08)
        assert outposts[-1].source_age_ms >= 300
        assert outpost_validity(outposts[-1]) == (False, False, False, False)
        send(0x0311, outpost_payload(3, r_status=4, b_status=1, age=0), 1)
        spin(0.08)
        assert outposts[-1].sample_seq == 3
        assert outpost_validity(outposts[-1]) == (True, True, True, True)
        # v2 adds only optional signed outpost activation parameters. The old
        # four fields and serial ordering have exactly the same meaning.
        payload_v2 = bytearray(outpost_payload(4, mask=0x3F, age=0, version=2))
        payload_v2.extend(struct.pack('<iiH', -9, 0, 0))
        send(0x0311, payload_v2, 1)
        spin(0.08)
        m = outposts[-1]
        assert m.sample_seq == 4, 'v2 outpost activation input must be accepted'
        assert m.outpost_r_activation_known and m.outpost_b_activation_known
        assert (m.outpost_r_activation_time_s, m.outpost_b_activation_time_s) == (-9, 0)
        spin(0.25)
        assert not outposts[-1].outpost_r_activation_known
        assert not outposts[-1].outpost_b_activation_known
        # Returning to v1 clears optional v2 facts rather than inheriting them.
        send(0x0311, outpost_payload(5, age=0), 1)
        spin(0.06)
        assert outposts[-1].sample_seq == 5
        assert not outposts[-1].outpost_r_activation_known
        assert not outposts[-1].outpost_b_activation_known
        stale_units = bytearray(outpost_payload(6, mask=0x3F, age=300, version=2))
        stale_units.extend(struct.pack('<iiH', 7, -3, 0))
        send(0x0311, stale_units, 1)
        spin(0.06)
        assert outpost_validity(outposts[-1]) == (False, False, False, False)
        assert outposts[-1].outpost_r_activation_known and outposts[-1].outpost_b_activation_known
        stale_activation = bytearray(outpost_payload(7, mask=0x3F, age=0, version=2))
        stale_activation.extend(struct.pack('<iiH', 7, -3, 300))
        send(0x0311, stale_activation, 1)
        spin(0.06)
        assert outpost_validity(outposts[-1]) == (True, True, True, True)
        assert not outposts[-1].outpost_r_activation_known
        assert not outposts[-1].outpost_b_activation_known
        interactions.clear()
        raw_frames.clear()
        # Only code-required referee commands are forwarded by default.
        send(0x0202, b'\0' * 14)
        spin(0.06)
        assert not raw_frames, 'unused referee command must not be published'
        radar, sentry = (9, 7) if own_team == 'red' else (109, 107)
        content = bytes(range(112))
        send(0x0301, struct.pack('<HHH', 0x0200, radar, sentry) + content)
        spin(0.08)
        assert len(interactions) == 1
        m = interactions[-1]
        assert (m.data_cmd_id, m.sender_id, m.receiver_id, m.bus, m.seq, m.tick_ms) == (
            0x0200, radar, sentry, 0, 1, 10)
        assert bytes(m.user_data) == content, 'custom payload must remain opaque'
        for subcmd, sender, receiver, payload, bus in (
            (0x0200, radar + 100, sentry, b'x', 0),  # wrong team
            (0x0200, sentry, sentry, b'x', 0),  # robot other than radar
            (0x0200, radar, sentry + 1, b'x', 0),  # wrong recipient
            (0x0120, radar, sentry, b'x', 0),  # not robot-to-robot data
            (0x0200, radar, sentry, b'x', 1),  # wrong physical referee bus
        ):
            send(0x0301, struct.pack('<HHH', subcmd, sender, receiver) + payload, bus)
        send(0x0301, struct.pack('<HHH', 0x0200, radar, sentry) + bytes(113))
        send(0x0301, b'\0' * 5)  # truncated interaction header
        spin(0.08)
        assert len(interactions) == 1, 'invalid radar envelope must not become data'
        send(0x0301, struct.pack('<HHH', 0x02FF, radar, sentry))
        spin(0.06)
        assert len(interactions) == 2 and not interactions[-1].user_data
        frames = dict(fake.build_round(120, own_team))
        frames[fake.CMD_GAME_STATUS] = struct.pack('<BHQ', 0x41, 300, 0x1122334455667788)
        hp = bytearray(frames[fake.CMD_ROBOT_HP])
        struct.pack_into('<H', hp, 12, 151)  # red outpost
        struct.pack_into('<H', hp, 16, 263)  # blue outpost
        frames[fake.CMD_ROBOT_HP] = bytes(hp)
        robot_status = frames[fake.CMD_ROBOT_STATUS]

        # Even the first status with unknown ID uses the operator's perspective.
        frames[fake.CMD_ROBOT_STATUS] = b'\x00' + robot_status[1:]
        for cmd, data in frames.items():
            send(cmd, data)
        spin(0.12)
        assert games and (games[-1].game_type, games[-1].game_progress,
                          games[-1].stage_remain_time) == (1, 4, 300)
        assert games[-1].sync_time_stamp == 0x1122334455667788, 'unaligned game timestamp'
        expected = [151, 1, 1, 263] if own_team == 'red' else [263, 2, 1, 151]
        assert summaries and len(summaries[-1].data) == 14
        assert [summaries[-1].data[i] for i in (5, 6, 7, 13)] == expected
        assert summaries[-1].data[10] == 5000, 'protocol ally-base field retains ally perspective'
        first_age = summaries[-1].data[12]
        deadline = time.monotonic() + 0.3
        while summaries[-1].data[12] <= first_age and time.monotonic() < deadline:
            spin(0.01)
        assert summaries[-1].data[12] > first_age, 'source age advances without new source frames'

        # A wrong (opposite), unknown, or matching referee ID never changes that side.
        wrong_id = 107 if own_team == 'red' else 7
        for reported_id in (wrong_id, 0, 7 if own_team == 'red' else 107):
            send(fake.CMD_ROBOT_STATUS, bytes([reported_id]) + robot_status[1:])
            spin(0.06)
            assert statuses[-1].robot_id == reported_id, 'raw referee ID remains observable'
            assert [summaries[-1].data[i] for i in (5, 6, 7, 13)] == expected
        send(fake.CMD_ROBOT_STATUS, bytes([wrong_id]) + robot_status[1:])
        send(fake.CMD_GAME_STATUS, frames[fake.CMD_GAME_STATUS])
        send(fake.CMD_SENTRY_INFO, frames[fake.CMD_SENTRY_INFO])
        spin(0.04)
        request = SentryCommand(posture=1, remote_allowance_times=1)
        cmdpub.publish(request)
        spin(0.13)
        assert any((bits >> 13) & 15 == 1 for bits in sentry_frames()), 'wrong referee ID must not veto purchase'

        spin(0.45)
        count = len(summaries)
        spin(0.08)
        assert len(summaries) == count, 'stale HP/ammo data must stop live summaries'

        # Robot status is now stale; purchases only depend on the fresh data they use.
        send(fake.CMD_GAME_STATUS, frames[fake.CMD_GAME_STATUS])
        send(fake.CMD_SENTRY_INFO, frames[fake.CMD_SENTRY_INFO])
        cmdpub.publish(SentryCommand(posture=1, remote_allowance_times=2))
        received.clear()
        spin(0.16)
        assert any((bits >> 13) & 15 == 2 for bits in sentry_frames()), 'stale referee ID must not veto configured sender'

        # Identity changes do not remove freshness or monotonic-counter rule checks.
        spin(0.45)
        send(fake.CMD_GAME_STATUS, frames[fake.CMD_GAME_STATUS])
        received.clear()
        cmdpub.publish(SentryCommand(posture=1, remote_allowance_times=3))
        spin(0.23)
        assert not sentry_frames(), 'stale sentry counters still reject purchases'
        send(fake.CMD_SENTRY_INFO, frames[fake.CMD_SENTRY_INFO])
        send(fake.CMD_GAME_STATUS, frames[fake.CMD_GAME_STATUS])
        cmdpub.publish(SentryCommand(posture=1, remote_allowance_times=4))
        received.clear()
        spin(0.23)
        assert not sentry_frames(), 'remote request counter may only advance by one'

        modepub.publish(Int32(data=2))
        spinpub.publish(Float32(data=3.0))
        vel = Twist()
        vel.linear.x = 0.2
        velpub.publish(vel)
        spin(0.1)
        spin(0.3)
        moves = [struct.unpack('<fff', p) for name, p, _ in received if name == 'chassis_data']
        assert moves and moves[-1] == (0.0, 0.0, 0.0), 'watchdog stops all velocity axes'
    finally:
        if proc is not None:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        os.close(master)
        os.close(slave)


try:
    for own_team in ('red', 'blue'):
        check_team(own_team)
    print('PASS: manual red/blue, referee IDs, native wire, radar envelope, terminal outpost '
          'validation/sequence/freshness, fold feedback, purchase gates and watchdog')
finally:
    node.destroy_node()
    rclpy.shutdown()
