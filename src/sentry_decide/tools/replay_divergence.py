#!/usr/bin/env python3
"""Inspect pure-RL pauses and rejected actions in a decision_trace JSONL file."""
import argparse
import json

KEYS = ('point', 'type', 'id', 'fire', 'free', 'ammo_mode', 'local_ammo_units',
        'heal_mode', 'posture', 'nav_mode', 'goal', 'route')


def diff_fields(raw, safe):
    return [key for key in KEYS if raw.get(key) != safe.get(key)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log')
    parser.add_argument('--limit', type=int, default=0)
    parser.add_argument('--dump', default='')
    args = parser.parse_args()
    total = paused = rejected = shown = 0
    output = open(args.dump, 'w', encoding='utf-8') if args.dump else None
    try:
        with open(args.log, encoding='utf-8') as stream:
            for line in stream:
                if not line.strip():
                    continue
                try:
                    record = json.loads(line)
                except json.JSONDecodeError:
                    continue  # Interrupted trailing log line.
                if 'fb' in record:
                    raise ValueError('Legacy arbitration trace: use its original tool version')
                total += 1
                is_paused = record.get('source') == 0 or record.get('rl_reason') != 'accepted'
                paused += is_paused
                fields = diff_fields(record.get('raw') or {}, record.get('safe') or {})
                rejected += bool(fields)
                if not is_paused and not fields:
                    continue
                if not args.limit or shown < args.limit:
                    print(f"seq={record['seq']} reason={record.get('rl_reason')} changed={','.join(fields)}")
                    shown += 1
                if output:
                    output.write(json.dumps(record, ensure_ascii=False) + '\n')
    finally:
        if output:
            output.close()
    print(f'total={total} paused={paused} rejected={rejected}')


if __name__ == '__main__':
    main()
