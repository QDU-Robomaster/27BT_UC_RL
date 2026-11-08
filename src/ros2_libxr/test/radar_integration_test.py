#!/usr/bin/env python3
"""Production radar decoder exercised through an isolated PTY, never hardware."""
import importlib.util
import os
import pty
import struct
import subprocess
import sys
import time
import tty
from pathlib import Path

os.environ['ROS_DOMAIN_ID'] = '196'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
import rclpy
from rm2027_interfaces.msg import RadarTelemetry, RobotInteraction

root = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location(
    'fake', root/'src/ros2_libxr/scripts/fake_lower_machine.py')
fake = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fake)
exe = Path(sys.argv[1]) if len(sys.argv) > 1 else (
    root/'install/ros2_libxr/lib/ros2_libxr/ros2_libxr_node')


def payload(epoch=0x12345678, sequence=0xFFFFFFFE):
    p = bytearray(104)
    p[:8] = bytes([1, 15, 5, 15, 15, 15, 15, 7])
    struct.pack_into('<II', p, 8, epoch, sequence)
    for i, (x, y) in enumerate(((123, 456), (2800, 1500), (0, 0), (2000, 999))):
        struct.pack_into('<HH', p, 16 + 4*i, x, y)
    struct.pack_into('<4H', p, 32, 111, 0, 333, 444)
    struct.pack_into('<4H', p, 40, 11, 22, 0, 44)
    for i in range(4):
        # Large values are legal wire values: no arbitrary 100% cap on buffs.
        struct.pack_into('<BHBBH', p, 48 + 7*i, 200+i, 60000+i, 210+i, 220+i, 50000+i)
    p[76:80] = bytes([0, 1, 2, 3])
    p[80] = 6
    struct.pack_into('<HHII', p, 82, 777, 888, 0xAABBCCDD, 0x55667788)
    struct.pack_into('<3H', p, 94, 123, 456, 0)
    return p


rclpy.init()
node = rclpy.create_node('radar_integration_test')
telemetry, interactions = [], []
node.create_subscription(RadarTelemetry, '/referee/radar_telemetry', telemetry.append, 50)
node.create_subscription(RobotInteraction, '/referee/robot_interaction', interactions.append, 100)


def check_team(team):
    master, slave = pty.openpty()
    tty.setraw(master)
    tty.setraw(slave)
    os.set_blocking(master, False)
    proc = None
    radar, sentry = (9, 7) if team == 'red' else (109, 107)

    def spin(seconds=0.08):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
            try:
                os.read(master, 65536)
            except BlockingIOError:
                pass

    def send(data, subcmd=0x0201, sender=None, receiver=None, bus=0):
        header = struct.pack('<HHH', subcmd, radar if sender is None else sender,
                             sentry if receiver is None else receiver)
        raw = fake.ref_frame(0x0301, header + data, 1)
        wire = struct.pack('<BBHI', bus, 1, len(raw), 10) + raw.ljust(128, b'\0')
        os.write(master, fake.pack('ref_frame', wire, 10000))

    def expect_latest(sequence, epoch=0x12345678):
        assert telemetry
        msg = telemetry[-1]
        assert (msg.pipeline_epoch, msg.sequence) == (epoch, sequence)
        return msg

    try:
        proc = subprocess.Popen([
            str(exe), '--ros-args', '-p', f'port:={os.ttyname(slave)}',
            '-p', f'own_team:={team}'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        spin(0.65)
        assert proc.poll() is None
        telemetry.clear()
        interactions.clear()

        # Authentication remains in the official outer envelope. A different
        # team, non-radar robot, different recipient, bus or subcmd cannot decode.
        for kwargs in ({'sender': radar + 100}, {'sender': sentry},
                       {'receiver': sentry + 1}, {'bus': 1}, {'subcmd': 0x0200}):
            send(payload(), **kwargs)
        spin()
        assert not telemetry
        assert any(m.data_cmd_id == 0x0200 for m in interactions), 'opaque interaction still publishes'

        malformed = [payload()[:-1], payload() + b'\0']
        for offset, value in ((0, 2), (7, 8), (81, 1), (76, 4), (80, 0), (80, 7),
                              (100, 1), (101, 1), (102, 1), (103, 1)):
            p = payload()
            p[offset] = value
            malformed.append(p)
        for offset in range(1, 7):
            p = payload()
            p[offset] |= 0x10
            malformed.append(p)
        p = payload()
        p[1], p[2] = 1, 2  # visible must be a subset of known positions
        malformed.append(p)
        for offset, coordinate in ((16, 2801), (18, 1501)):
            p = payload()
            struct.pack_into('<H', p, offset, coordinate)
            malformed.append(p)
        for p in malformed:
            send(p)
        spin(0.15)
        assert not telemetry, 'malformed radar snapshots must not create typed state'

        original = payload()
        send(original)
        spin()
        msg = expect_latest(0xFFFFFFFE)
        assert msg.header.frame_id == 'referee_field'
        expected_ids = [101, 103, 104, 107] if team == 'red' else [1, 3, 4, 7]
        assert [r.official_robot_id for r in msg.robots] == expected_ids
        for i, r in enumerate(msg.robots):
            assert (r.position_known, r.hp_known, r.ammo_known, r.buff_known,
                    r.major_status_known) == (True, True, True, True, True)
            assert r.visible == bool(5 & (1 << i))
            assert r.major_status == i
            assert (r.healing_buff, r.cooling_buff, r.defence_buff,
                    r.negative_defence_buff, r.attack_buff) == (
                        200+i, 60000+i, 210+i, 220+i, 50000+i)
        assert abs(msg.robots[0].x_m - 1.23) < 1e-5
        assert abs(msg.robots[0].y_m - 4.56) < 1e-5
        assert (msg.robots[1].x_m, msg.robots[1].y_m) == (28.0, 15.0)
        assert [r.hp for r in msg.robots] == [111, 0, 333, 444], 'known zero HP remains a death report'
        assert [r.ammo for r in msg.robots] == [11, 22, 0, 44]
        assert (msg.macro_known, msg.enemy_remaining_coins, msg.enemy_cumulative_coins,
                msg.enemy_gain_word, msg.enemy_detection_control_word) == (
                    True, 777, 888, 0xAABBCCDD, 0x55667788)
        assert (msg.sentry_posture_known, msg.sentry_posture) == (True, 6)
        assert (msg.armor_known, msg.armor_x_mm, msg.armor_y_mm, msg.armor_radius_mm) == (
            True, 123, 456, 0), 'armor uses millimetres and radius zero is allowed'
        assert bytes(interactions[-1].user_data) == bytes(original), 'transparent bytes stay unchanged'

        count = len(telemetry)
        for sequence in (0xFFFFFFFE, 0xFFFFFFFD, 0x7FFFFFFE):
            send(payload(sequence=sequence))
        bad = payload(sequence=0xFFFFFFFF)
        bad[80] = 7
        send(bad)
        spin()
        assert len(telemetry) == count, 'duplicate, old, half-range or malformed newer frames never publish'
        send(payload(sequence=0xFFFFFFFF))
        spin()
        expect_latest(0xFFFFFFFF)
        send(payload(sequence=0))
        spin()
        expect_latest(0)

        # Identical values with a new broadcast sequence are still a new sample.
        send(payload(sequence=1))
        spin()
        expect_latest(1)
        assert len(telemetry) == count + 3

        # Unknown fields have no value authority and must not inherit anything.
        # Out-of-field coordinates / status codes are ignored while unknown.
        p = payload(sequence=2)
        p[1:8] = b'\0' * 7
        p[16:32] = b'\xff' * 16
        p[76:81] = b'\xff' * 5
        send(p)
        spin()
        msg = expect_latest(2)
        for r in msg.robots:
            assert not any((r.position_known, r.visible, r.hp_known, r.ammo_known,
                            r.buff_known, r.major_status_known))
            assert r.hp == 65535, 'unknown HP must not become synthetic HP=0'
            assert (r.x_m, r.y_m, r.ammo, r.attack_buff, r.major_status) == (0, 0, 0, 0, 0)
        assert not any((msg.macro_known, msg.sentry_posture_known, msg.armor_known))
        assert (msg.enemy_remaining_coins, msg.enemy_gain_word, msg.sentry_posture,
                msg.armor_x_mm) == (0, 0, 0, 0)

        # Masks are independent across four robots and five information kinds.
        p = payload(sequence=3)
        p[1:8] = bytes([1, 1, 2, 4, 8, 1, 0])
        send(p)
        spin()
        msg = expect_latest(3)
        assert [r.position_known for r in msg.robots] == [True, False, False, False]
        assert [r.hp_known for r in msg.robots] == [False, True, False, False]
        assert [r.ammo_known for r in msg.robots] == [False, False, True, False]
        assert [r.buff_known for r in msg.robots] == [False, False, False, True]
        assert [r.major_status_known for r in msg.robots] == [True, False, False, False]

        # A decoder/pipeline restart gets a separate sequence namespace and
        # begins with a complete unknown snapshot rather than carrying caches.
        p = payload(epoch=0x87654321, sequence=0)
        p[1:8] = b'\0' * 7
        send(p)
        spin()
        msg = expect_latest(0, epoch=0x87654321)
        assert all(not r.hp_known and r.hp == 65535 for r in msg.robots)
        assert not msg.macro_known
        # No periodic timer fabricates new radar samples when the link is idle.
        count = len(telemetry)
        spin(0.2)
        assert len(telemetry) == count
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
    print('PASS: radar red/blue IDs, authenticated envelope, 104-byte validation, full snapshots, '
          'independent unknown masks, all telemetry fields, sequence wrap and pipeline restart')
finally:
    node.destroy_node()
    rclpy.shutdown()
