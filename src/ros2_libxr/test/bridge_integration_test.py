#!/usr/bin/env python3
"""新架构桥集成测试：伪终端上模拟下位机。

验证：
  sentry_ref → /referee/summary 全字段搬运（全部为具名业务字段）
  fold_state → /fold_state
  /ref_tx  → 4 条串口哨兵指令话题（一字段一帧）
  /fold_cmd → fold_cmd；非法值（>2）不下发
"""
import os
import pty
import struct
import subprocess
import sys
import tty
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8
from rm2027_interfaces.msg import RefereeSummary, SentryCommand

# ---------------------------------------------------------------- SharedTopic 线格式
CRC8_TAB = []
for i in range(256):
    c = i
    for _ in range(8):
        c = (c >> 1) ^ 0x8C if c & 1 else c >> 1
    CRC8_TAB.append(c)

CRC32_TAB = []
for i in range(256):
    c = i
    for _ in range(8):
        c = (c >> 1) ^ 0xEDB88320 if c & 1 else c >> 1
    CRC32_TAB.append(c)


def crc8(data):
    c = 0xFF
    for b in data:
        c = CRC8_TAB[(c ^ b) & 0xFF]
    return c


def crc32(data):
    c = 0xFFFFFFFF
    for b in data:
        c = CRC32_TAB[(c ^ b) & 0xFF] ^ (c >> 8)
    return c & 0xFFFFFFFF


def topic_crc(name):
    return crc32(name.encode())


def encode(topic, payload, ts_us=1000):
    head = bytearray(16)
    head[0] = 0x5A
    n = len(payload)
    head[1:4] = n.to_bytes(3, 'little')
    head[4:8] = topic_crc(topic).to_bytes(4, 'little')
    head[8:14] = ts_us.to_bytes(6, 'little')
    head[14] = 0x01
    head[15] = crc8(head[:15])
    body = bytes(head) + payload
    return body + bytes([crc8(body)])


class Parser:
    def __init__(self):
        self.buf = b''
        self.frames = []

    def feed(self, data):
        self.buf += data
        while True:
            i = self.buf.find(b'\x5a')
            if i < 0:
                self.buf = b''
                return
            if len(self.buf) - i < 17:
                self.buf = self.buf[i:]
                return
            head = self.buf[i:i + 16]
            n = int.from_bytes(head[1:4], 'little')
            if len(self.buf) - i < 17 + n:
                self.buf = self.buf[i:]
                return
            frame = self.buf[i:i + 17 + n]
            if crc8(frame[:-1]) == frame[-1] and crc8(head[:15]) == head[15]:
                self.frames.append((int.from_bytes(head[4:8], 'little'),
                                    frame[16:16 + n]))
            self.buf = self.buf[i + 17 + n:]


# ---------------------------------------------------------------- sentry_ref 载荷
PACK_FMT = (
    '<'
    'B' 'B'                    # robot_id, robot_level
    'H' 'H' 'H' 'H' 'H'        # remain_hp, max_hp, cooling, heat, power_limit
    '3B'                       # 三项电源输出，逐项0/1
    'BB' 'H' 'Q'               # game_type, game_progress, stage_remain, sync
    '3H2BH2B'                  # 弹量/远程次数/复活资格/费用/基础姿态/机关标志
    '34B'                      # RFID 独立字段，逐项0/1
    'H' 'H' 'H'                # bullet_17_remain, our_outpose, red_base
    '13f'                      # 己方地面位置(10: 重装+3+4+保留4) + robot_pos(3)
    'B'                        # referee_alive
    '6H' 'h' '3H'               # 全量血量+R/B前哨 / 伤害差 / 控制度+金币
    '16B' 'H' 'B' '6B'         # field_event
    'B' 'H' '7B'               # sentry_info 扩展
    'I'                        # radar_sequence
    + 'HBBffBHBBHBBHBB' * 4    # radar robots
    + 'HHBBBHHH'               # 金币 / 敌哨兵姿态 / 装甲
    + 'ff'                     # map（操作手指点坐标）
    + 'BBHBBiiBHhi'            # custom control
)

ROBOT0 = (101, 1, 1, 2.5, 3.5, 1, 400, 1, 10, 20, 30, 5, 200, 1, 0)
ROBOT1 = (102, 1, 0, 0.0, 0.0, 1, 65535, 0, 0, 0, 0, 0, 0, 1, 1)
ROBOT2 = (103,) + ROBOT1[1:]
ROBOT3 = (107,) + ROBOT1[1:]


def build_pack():
    return struct.pack(
        PACK_FMT,
        7, 3,                      # robot_id, level
        250, 400, 45, 240, 60,     # hp/max/cooling/heat/power
        1, 0, 1,                  # 云台/底盘/发射输出
        1, 4, 300, 0x1122334455667788,  # 比赛类型、阶段、剩时、时间戳
        3000, 300, 513, 1, 0, 777, 2, 1,  # 具名购买/复活/姿态状态
        1, 0, 1, *([0] * 30), 1,   # RFID 首/第3/末字段为true
        80, 1100, 500,            # 弹量 / 己方前哨 / 基地
        1.0, 2.0, 5.0, 6.0, 7.0, 8.0, 0.0, 0.0, 0.0, 0.0,  # 重装/3/4 + 保留
        9.0, 8.0, 90.0,           # robot_pos
        1,                        # referee_alive
        300, 280, 260, 800, 1150, 850,  # ally hp + 敌基地 + R/B 前哨
        -15, 120, 100,            # 伤害差 / 控制度
        500,                      # 金币
        1, 2, 0, 1, 2, 0, 1,      # field_event 状态们
        1, 0, 1, 2, 0, 1, 2, 0, 1,
        120, 3,                   # dart time/target
        1, 0, 2, 1, 0, 2,         # rmul
        1, 1000, 1,               # out_of_combat / team / strengthened
        10, 20, 30, 40, 50, 60,   # 姿态剩余时间
        77,                       # radar_sequence
        *ROBOT0, *ROBOT1, *ROBOT2, *ROBOT3,
        55, 66, 1, 4,             # 敌金币 / 敌哨兵姿态
        1, 12, 34, 56,            # 装甲
        6.5, 7.5,                 # map 指点坐标
        1, 1, 42,                 # cc version/type/seq
        2, 4, -60, 45, 0x0F, 20, 5, 99,   # 前哨/激活/mask/age/event
    )


def main():
    exe = sys.argv[1]
    rclpy.init()
    node = Node('bridge_integration_test')
    summaries, folds, modes = [], [], []
    node.create_subscription(RefereeSummary, '/referee/summary', summaries.append, 10)
    node.create_subscription(UInt8, '/fold_state', folds.append, 10)
    node.create_subscription(UInt8, '/chassis_mode', modes.append, 10)
    mode_pub = node.create_publisher(UInt8, '/chassis_mode_cmd', 10)
    ref_tx_pub = node.create_publisher(SentryCommand, '/ref_tx', 10)
    fold_cmd_pub = node.create_publisher(UInt8, '/fold_cmd', 10)

    master, slave = pty.openpty()
    tty.setraw(master)
    tty.setraw(slave)
    os.set_blocking(master, False)
    parser = Parser()

    proc = subprocess.Popen(
        [str(exe), '--ros-args', '-p', f'port:={os.ttyname(slave)}'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
            try:
                parser.feed(os.read(master, 65536))
            except BlockingIOError:
                pass

    try:
        spin(0.5)
        assert proc.poll() is None, 'bridge died'

        os.write(master, encode('sentry_ref', build_pack()))
        os.write(master, encode('fold_state', bytes([3])))
        spin(0.5)

        assert summaries, 'no /referee/summary received'
        m = summaries[-1]
        assert m.referee_alive is True
        assert m.robot_id == 7 and m.robot_level == 3
        assert m.remain_hp == 250 and m.max_hp == 400
        assert m.power_gimbal_output and not m.power_chassis_output and m.power_launcher_output
        assert m.game_type == 1 and m.game_progress == 4
        assert m.stage_remain_time == 300
        assert m.exchanged_bullet_num == 3000
        assert m.exchanged_bullet_times == 300
        assert m.exchanged_blood_times == 513
        assert m.could_risen_free is True
        assert m.risen_cost == 777
        assert m.current_state == 2 and m.own_mech_state is True
        assert m.out_of_combat is True and m.team_allowance_left == 1000
        assert m.posture_strengthened is True and m.attack_pose_remain_s == 10
        assert m.own_base is True and m.own_highland_center is False
        assert m.enemy_highland_center is True
        assert m.enemy_tunnel_zrapezium_up is True
        assert m.enemy_tunnel_zrapezium_down is False
        assert m.bullet_17_remain == 80 and m.our_outpose == 1100 and m.red_base == 500
        assert m.ally_1_hp == 300 and m.enemy_base == 800 and m.damage_difference == -15
        assert m.remaining_gold_coin == 500
        assert m.fortress_r_state == 1 and m.outpost_r_control == 1 and m.outpost_b_control == 2
        assert abs(m.heavy_x - 1.0) < 1e-6 and abs(m.standard_4_y - 8.0) < 1e-6
        assert abs(m.x - 9.0) < 1e-6 and abs(m.angle - 90.0) < 1e-6
        assert m.radar_sequence == 77
        assert m.radar_robot_id[0] == 101 and abs(m.radar_x[0] - 2.5) < 1e-6
        assert m.radar_hp[0] == 400 and m.radar_hp[1] == 65535
        assert m.radar_major_status[1] == 1
        assert m.enemy_coins_remaining == 55 and m.enemy_sentry_posture == 4
        assert m.armor_x_mm == 12 and m.armor_radius_mm == 56
        assert abs(m.map_target_x - 6.5) < 1e-6 and m.map_target_y == 7.5
        assert m.cc_sequence == 42 and m.r_outpost_status == 2
        assert m.r_mechanism_time == -60 and m.cc_event_param == 99

        assert folds and folds[-1].data == 3, 'no /fold_state'

        # 上行：一条 /ref_tx → 4 帧串口话题
        parser.frames.clear()
        ref_tx_pub.publish(SentryCommand(buy_bullet_num=100,
                                         remote_buy_bullet_times=301,
                                         remote_buy_hp_times=514,
                                         state=2))
        spin(0.5)
        got = {crc: payload for crc, payload in parser.frames}
        assert got.get(topic_crc('sentry_buy_bullet_num')) == struct.pack('<H', 100)
        assert got.get(topic_crc('sentry_remote_buy_bullet_times')) == struct.pack('<H', 301)
        assert got.get(topic_crc('sentry_remote_buy_hp_times')) == struct.pack('<H', 514)
        assert got.get(topic_crc('sentry_state')) == bytes([2])

        # fold_cmd 合法值下发、非法值拦截
        parser.frames.clear()
        fold_cmd_pub.publish(UInt8(data=1))
        spin(0.3)
        assert parser.frames and parser.frames[0][0] == topic_crc('fold_cmd')
        assert parser.frames[0][1] == bytes([1])
        parser.frames.clear()
        fold_cmd_pub.publish(UInt8(data=3))
        spin(0.3)
        assert not parser.frames, 'fold_cmd=3 must be rejected'

        # 模式双向同名LibXR话题，ROS命令与实际反馈各自独立。
        for mode in range(4):
            parser.frames.clear()
            mode_pub.publish(UInt8(data=mode))
            spin(0.15)
            assert parser.frames == [(topic_crc('chassis_mode'), bytes([mode]))]
            previous = len(modes)
            os.write(master, encode('chassis_mode', bytes([mode])))
            spin(0.15)
            assert len(modes) == previous + 1 and modes[-1].data == mode
        parser.frames.clear()
        previous = len(modes)
        mode_pub.publish(UInt8(data=4))
        os.write(master, encode('chassis_mode', bytes([4])))
        os.write(master, encode('chassis_mode', b''))
        os.write(master, encode('chassis_mode', bytes([2, 3])))
        spin(0.2)
        assert not parser.frames and len(modes) == previous

        print('PASS: bridge pure mapping (sentry_ref/fold_state downlink, '
              'ref_tx/fold_cmd uplink)')
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
        os.close(master)
        os.close(slave)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
