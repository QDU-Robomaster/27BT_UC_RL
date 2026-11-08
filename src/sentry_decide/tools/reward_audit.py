#!/usr/bin/env python3
"""奖励权重审计：用"胜负"反查每一项奖励的符号对不对。

思路（来自 BNBU RMUC-OfflineRL 的做法）：
拿一批对局，把每局**各项奖励的累计值**当特征、**是否获胜**当标签，做逻辑回归。
若某项权重学出来符号与人工设定相反（例如"卡位"本该帮我们赢，回归系数却是负），
说明这一项在当前的量级下是**反作用**的，应该降权或删掉。

用法：
  # 1) 采集：每局一行，列名 = 奖励项名，最后一列 win(0/1)
  #    episode,r_kill,r_outpost,r_retake,r_defense,r_win,...,win
  python3 tools/reward_audit.py episodes.csv

  # 2) 想声明"哪些项应该是正相关/负相关"（可选）
  python3 tools/reward_audit.py episodes.csv --expect r_death=- r_violation=-

输出：
  每项的系数（标准化后）、符号是否与预期一致、以及整体 AUC。
  系数接近 0 → 该项对胜负没有解释力（可能量级太小，白给）；
  符号相反   → 该项在"帮你输"，必须处理。
"""
import argparse
import csv
import json
import math
import sys


def load(path):
    rows = list(csv.DictReader(open(path, encoding='utf-8')))
    if not rows:
        sys.exit('空文件')
    cols = [c for c in rows[0].keys() if c not in ('episode', 'win')]
    X = [[float(r[c] or 0.0) for c in cols] for r in rows]
    y = [1.0 if float(r['win']) > 0.5 else 0.0 for r in rows]
    return cols, X, y


def standardize(X):
    n, m = len(X), len(X[0])
    mu = [sum(X[i][j] for i in range(n)) / n for j in range(m)]
    sd = []
    for j in range(m):
        v = sum((X[i][j] - mu[j]) ** 2 for i in range(n)) / max(1, n - 1)
        sd.append(math.sqrt(v) or 1.0)
    Z = [[(X[i][j] - mu[j]) / sd[j] for j in range(m)] for i in range(n)]
    return Z, mu, sd


def fit_logistic(Z, y, iters=3000, lr=0.5, l2=1e-3):
    n, m = len(Z), len(Z[0])
    w = [0.0] * m
    b = 0.0
    for _ in range(iters):
        gw = [0.0] * m
        gb = 0.0
        for i in range(n):
            z = b + sum(w[j] * Z[i][j] for j in range(m))
            p = 1.0 / (1.0 + math.exp(-max(-30.0, min(30.0, z))))
            e = p - y[i]
            for j in range(m):
                gw[j] += e * Z[i][j]
            gb += e
        for j in range(m):
            w[j] -= lr * (gw[j] / n + l2 * w[j])
        b -= lr * gb / n
    return w, b


def auc(scores, y):
    pos = [s for s, t in zip(scores, y) if t > 0.5]
    neg = [s for s, t in zip(scores, y) if t <= 0.5]
    if not pos or not neg:
        return float('nan')
    wins = sum(1.0 for a in pos for b in neg if a > b) + 0.5 * sum(1.0 for a in pos for b in neg if a == b)
    return wins / (len(pos) * len(neg))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--expect', nargs='*', default=[], help='如 r_death=- r_violation=- r_kill=+')
    a = ap.parse_args()

    cols, X, y = load(a.csv)
    if len(set(y)) < 2:
        sys.exit('样本里只有一种结果（全胜或全负），无法审计')
    Z, mu, sd = standardize(X)
    w, b = fit_logistic(Z, y)
    scores = [b + sum(w[j] * Z[i][j] for j in range(len(cols))) for i in range(len(Z))]

    expect = {}
    for e in a.expect:
        k, v = e.split('=')
        expect[k] = 1 if v.startswith('+') else -1

    print(f'样本 {len(y)} 局（胜 {int(sum(y))} / 负 {len(y)-int(sum(y))}），AUC = {auc(scores, y):.3f}\n')
    print(f'{"项":<18}{"标准化系数":>12}{"符号":>6}{"预期":>6}  结论')
    bad = []
    for j, c in enumerate(cols):
        s = '+' if w[j] > 0 else '-'
        exp = expect.get(c)
        exp_s = '+' if exp == 1 else ('-' if exp == -1 else ' ')
        if exp is None:
            note = '强正' if w[j] > 0.5 else ('强负' if w[j] < -0.5 else '几乎无解释力')
        elif exp == 1 and w[j] <= 0:
            note = '❌ 反了（应正相关）'
            bad.append(c)
        elif exp == -1 and w[j] >= 0:
            note = '❌ 反了（应负相关）'
            bad.append(c)
        else:
            note = '✅'
        print(f'{c:<18}{w[j]:>12.3f}{s:>6}{exp_s:>6}  {note}')

    if bad:
        print(f'\n需要处理（符号与预期相反）：{", ".join(bad)}')
        print('处理方式优先级：① 降权到 1/3 以下 ② 把该项改成"条件触发"（只在真的有用时才给）'
              ' ③ 删掉，改用别的信号 ④ 检查是不是被刷分（加事件唯一性/上限）')
    else:
        print('\n未发现符号冲突。')


if __name__ == '__main__':
    main()
