#!/usr/bin/env python3
"""Retired six-head/13-integer inference entry point.

The raw-v10 observer is hrl_observation_node.py; paired inference lives in
hrl_inference_node.py. This retired entry never loads a fallback or old model.
"""

def main():
    raise SystemExit('Legacy six-head RL inference removed. Use hrl_inference_node.py with a verified Manager/Worker pair, or hrl_observation_node.py to inspect observations.')


if __name__ == '__main__':
    main()
