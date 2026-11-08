#!/usr/bin/env python3
"""从 decision_log（JSONL）里找出分歧点，并导出成可复算的帧。

用法：
  # 1) 列出所有"RL 与保底分歧"的帧 + 分歧字段
  python3 tools/replay_divergence.py /tmp/match1.jsonl

  # 2) 只看前 20 条，并把帧导出（obs+mask+rl+fb）供 open-loop 复算
  python3 tools/replay_divergence.py /tmp/match1.jsonl --limit 20 --dump /tmp/div.jsonl

  # 3) 只看"保底与最终决策不一致"（= 被 Guard 改写的帧）
  python3 tools/replay_divergence.py /tmp/match1.jsonl --by guard

输出的每一行形如：
  t=  62.35  seq=1247  RL(point=110,tunnel=-1,type=1,id=7,fire=1)  !=  保底(point=109,...)
"""
import argparse
import json
import sys

KEYS = ("point", "tunnel", "type", "id", "fire", "free")


def diff_fields(a, b):
    return [k for k in KEYS if a.get(k) != b.get(k)]


def fmt(d):
    if d is None:
        return "null"
    return (f"point={d['point']},tunnel={d['tunnel']},type={d['type']},"
            f"id={d['id']},fire={d['fire']},free={d['free']}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--by", choices=["arb", "guard"], default="arb",
                    help="arb = RL 与保底分歧；guard = 保底/最终决策被 Guard 改写")
    ap.add_argument("--limit", type=int, default=0, help="最多打印多少条（0 = 全部）")
    ap.add_argument("--dump", default="", help="把命中的帧写成 JSONL（obs+mask+rl+fb）")
    a = ap.parse_args()

    total = fresh = arb = guard = no_rl = 0
    out = open(a.dump, "w") if a.dump else None
    shown = 0
    for line in open(a.log, encoding="utf-8"):
        line = line.strip()
        if not line:
            continue
        try:
            r = json.loads(line)
        except json.JSONDecodeError:
            continue                      # 末尾被 Ctrl-C 截断的行
        total += 1
        if r.get("rl_fresh"):
            fresh += 1
        else:
            no_rl += 1

        rl, fb, safe = r.get("rl"), r.get("fb"), r.get("safe")
        hit = False
        if a.by == "arb":
            # 只有"RL 新鲜且与保底不同"才算分歧；影子模式下 source 恒为保底
            if rl is not None and r.get("rl_fresh") and fb is not None:
                d_rl = diff_fields(rl, fb)
                if d_rl:
                    arb += 1
                    hit = True
                    if not a.limit or shown < a.limit:
                        print(f"t={r['t']:8.2f} seq={r['seq']:6d}  分歧字段={','.join(d_rl)}\n"
                              f"    RL   : {fmt(rl)}\n"
                              f"    保底 : {fmt(fb)}\n"
                              f"    最终 : {fmt(safe)}")
                        shown += 1
        else:
            d_guard = diff_fields(fb, safe) if fb and safe else []
            if d_guard:
                guard += 1
                hit = True
                if not a.limit or shown < a.limit:
                    print(f"t={r['t']:8.2f} seq={r['seq']:6d}  Guard 改写={','.join(d_guard)}\n"
                          f"    保底 : {fmt(fb)}\n"
                          f"    最终 : {fmt(safe)}")
                    shown += 1

        if hit and out:
            out.write(json.dumps({"t": r["t"], "seq": r["seq"], "obs": r["obs"],
                                  "mask": r["mask"], "rl": rl, "fb": fb, "safe": safe},
                                 ensure_ascii=False) + "\n")

    if out:
        out.close()
        print(f"\n已导出命中帧到 {a.dump}")

    print(f"\n统计：总帧 {total}｜RL 新鲜 {fresh}（{100.0*fresh/max(1,total):.1f}%）"
          f"｜RL 缺失 {no_rl}｜仲裁分歧 {arb}｜Guard 改写 {guard}")


if __name__ == "__main__":
    main()
