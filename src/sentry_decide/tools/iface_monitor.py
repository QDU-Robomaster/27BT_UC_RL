#!/usr/bin/env python3
"""哨兵接口数据流看板：把决策层每条接口的实时状态渲染成一张表。

## 为什么需要它

需求是"哨兵的各个接口我要能看到数据流，怎么进来的我不管"。决策层每秒把
`RosPorts` 里每条链路的统计发到 `/sentry/iface_status`（一行 JSON），本脚本
订阅它并刷新成表。表里能直接看出：

  - 每条接口**有没有数据**（count 一直是 0 就是没接上）
  - **频率对不对**（odom 该 20 Hz，referee 该 ~10 Hz，rate_hz 明显偏低就是丢包）
  - **多久没更新**（age_s 涨上去就是断了，比 count 更能说明"现在"的状态）
  - **丢了多少帧**（dropped > 0 说明消息格式或内容不合法，被适配层拒收）
  - 方向（in = 决策层订阅，out = 决策层发布）

## 用法

    python3 tools/iface_monitor.py                    # 持续刷新
    python3 tools/iface_monitor.py --once             # 打一张表就退出（脚本里用）
    python3 tools/iface_monitor.py --topic /sentry/iface_status
    python3 tools/iface_monitor.py --stale-warn 1.0   # age 超过 1 s 标红

依赖：rclpy（source /opt/ros/jazzy/setup.bash）。
"""
import argparse
import json
import sys
import threading
import time

# ANSI 颜色：只在真终端里用，重定向到文件时自动关掉，免得日志里全是转义码
_USE_COLOR = sys.stdout.isatty()
def _c(code, s):
    """给字符串上色。参数 code — ANSI 码；s — 文本。返回上色后的字符串。"""
    return f"\033[{code}m{s}\033[0m" if _USE_COLOR else s

RED = lambda s: _c("31", s)
GREEN = lambda s: _c("32", s)
YELLOW = lambda s: _c("33", s)
DIM = lambda s: _c("2", s)
BOLD = lambda s: _c("1", s)


class Monitor:
    """订阅 /sentry/iface_status 并把最新一帧存下来。

    参数 topic — 要订阅的话题名。
    副作用：创建订阅；回调里更新 self.latest / self.recv_count / self.last_recv_s。
    """

    def __init__(self, topic):
        import rclpy
        import std_msgs.msg as sm

        self.latest = None          # 最近一帧解析后的 dict
        self.recv_count = 0         # 收到多少帧
        self.last_recv_s = None     # 最近一帧的本地到达时刻（单调秒）
        self.lock = threading.Lock()

        self.node = rclpy.create_node("iface_monitor")
        self.node.create_subscription(sm.String, topic, self._on_msg, 10)

    def _on_msg(self, msg):
        """收到一帧统计 JSON。参数 msg — std_msgs/String。副作用：更新内部状态。"""
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return  # 解析不了就丢，别让看板把节点搞崩
        with self.lock:
            self.latest = data
            self.recv_count += 1
            self.last_recv_s = time.monotonic()

    def snapshot(self):
        """取当前状态。返回 (data, recv_count, age_s)；还没收到过时 data 为 None。"""
        with self.lock:
            age = None if self.last_recv_s is None else time.monotonic() - self.last_recv_s
            return self.latest, self.recv_count, age


def render(data, recv_count, age_s, stale_warn, width):
    """把一帧统计渲染成多行文本。

    参数：
      data — 解析后的统计 dict；None = 还没收到
      recv_count — 收到帧数
      age_s — 距最近一帧多久，s；None = 没收到过
      stale_warn — 超过多少秒算陈旧（标黄）
      width — 表格总宽度
    返回：字符串（含换行，末尾无换行）。
    副作用：无（纯函数）。
    """
    if data is None:
        hint = (
            "决策层没起来？试试：ros2 run sentry_decide sentry_decide_node "
            "--ros-args -p own_team:=red -p data_source:=sim -p config_file:=<decision.yaml>"
        )
        return (f"{BOLD('哨兵接口数据流')}\n"
                f"  等待 /sentry/iface_status …（收到 {recv_count} 帧）\n"
                f"  {DIM(hint)}")

    src = data.get("data_source", "?")
    # guard_triggered 由决策层判定：只有实车模式下听到 "sim" 才算危险
    guard_triggered = data.get("guard_triggered", False)
    links = data.get("links", [])

    # 表头
    head = (f"{'接口':<14}{'方向':<5}{'话题':<26}{'类型':<42}"
            f"{'帧数':>9}{'频率Hz':>9}{'年龄s':>9}{'丢弃':>7}")
    lines = []
    title = f"哨兵接口数据流   数据源={BOLD(src)}   收到 {recv_count} 帧"
    if age_s is not None:
        title += f"   本帧年龄 {age_s:.2f}s"
    lines.append(title)
    if src == "sim":
        lines.append(YELLOW("  ⚠ 数据源 = sim（仿真/模拟）：本进程不得用于实车"))
    if guard_triggered:
        lines.append(RED("  ⚠ 实车模式下收到了自称 \"sim\" 的数据源："
                         "裁判快照已作废，车应处于停车状态"))
    lines.append("")
    lines.append(BOLD(head))
    lines.append("─" * min(width, len(head) + 8))

    n_in = n_out = n_dead = n_drop = 0
    for l in links:
        out = l.get("dir") == "out"
        count = int(l.get("count", 0))
        rate = float(l.get("rate_hz", 0.0))
        age = float(l.get("age_s", -1.0))
        dropped = int(l.get("dropped", 0))

        if out:
            n_out += 1
        else:
            n_in += 1
            # 入向接口：一帧都没收到 = 这条链路没接上，是最该看见的问题
            if count == 0:
                n_dead += 1
            elif age >= 0 and age > stale_warn:
                n_dead += 1
        if dropped:
            n_drop += dropped

        # 年龄列：-1 = 从没收到过（出向接口本来就不会"收到"，显示 —）
        if out:
            age_s_txt = "—"
        elif age < 0:
            age_s_txt = "从未"
        else:
            age_s_txt = f"{age:.2f}"

        row = (f"{l.get('name',''):<14}{'out' if out else 'in':<5}"
               f"{l.get('topic',''):<26}{l.get('type',''):<42}"
               f"{count:>9}{rate:>9.2f}{age_s_txt:>9}{dropped:>7}")

        # 上色规则：出向正常（绿）；入向没数据/陈旧（红）；入向有数据但丢过帧（黄）
        if out:
            row = DIM(row)
        elif count == 0 or (age >= 0 and age > stale_warn):
            row = RED(row)
        elif dropped:
            row = YELLOW(row)
        lines.append(row)

    lines.append("─" * min(width, len(head) + 8))
    summary = f"共 {len(links)} 条：订阅 {n_in} / 发布 {n_out}"
    if n_dead:
        summary += "   " + RED(f"其中 {n_dead} 条订阅没有新鲜数据")
    else:
        summary += "   " + GREEN("所有订阅都有新鲜数据")
    if n_drop:
        summary += "   " + YELLOW(f"累计丢弃 {n_drop} 帧")
    lines.append(summary)
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description="哨兵接口数据流看板")
    ap.add_argument("--topic", default="/sentry/iface_status", help="统计话题名")
    ap.add_argument("--once", action="store_true", help="打一张表就退出")
    ap.add_argument("--stale-warn", type=float, default=1.0,
                    help="订阅接口超过多少秒没更新算陈旧（默认 1.0）")
    ap.add_argument("--interval", type=float, default=1.0, help="刷新周期 s")
    ap.add_argument("--width", type=int, default=140, help="表格宽度")
    args = ap.parse_args()

    import rclpy

    rclpy.init()
    mon = Monitor(args.topic)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(mon.node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    try:
        if args.once:
            # --once：等最多 3 s 拿一帧，拿到就打印退出（给脚本/CI 用）
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and mon.snapshot()[0] is None:
                time.sleep(0.05)
            data, cnt, age = mon.snapshot()
            print(render(data, cnt, age, args.stale_warn, args.width))
            return 0 if data is not None else 1

        while True:
            data, cnt, age = mon.snapshot()
            # 原地重画：先回到左上角，再逐行覆盖，避免刷屏
            sys.stdout.write("\033[H\033[J" if _USE_COLOR else "")
            sys.stdout.write(render(data, cnt, age, args.stale_warn, args.width) + "\n")
            sys.stdout.flush()
            time.sleep(args.interval)
    except KeyboardInterrupt:
        return 0
    finally:
        # 顺序要紧：先停 executor 并等线程真的退出，再销毁节点。
        # 反过来做会让 spin 线程在节点已析构后访问它，退出时抛
        # "terminate called without an active exception"。
        executor.shutdown()
        thread.join(timeout=2.0)
        mon.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
