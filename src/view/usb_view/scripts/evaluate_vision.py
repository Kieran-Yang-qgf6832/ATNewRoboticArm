#!/usr/bin/env python3
"""入口：20 布局批量评估，含非重合堆叠矩阵。"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from usb_view.evaluation import (
    COUNT_CASES,
    DEFAULT_STACK_OFFSET,
    DEFAULT_STACK_YAW_DEG,
    EVAL_CASES,
    SUMMARY_JSON,
    main,
    make_cases,
)


def parse_args():
    parser = argparse.ArgumentParser(description="双目识别批量评估")
    parser.add_argument(
        "--case",
        choices=sorted(EVAL_CASES),
        action="append",
        help="只跑指定场景，可重复；默认跑旧四场景与数量三场景",
    )
    parser.add_argument("--stack-offset", type=float, default=DEFAULT_STACK_OFFSET)
    parser.add_argument("--stack-yaw-deg", type=float, default=DEFAULT_STACK_YAW_DEG)
    parser.add_argument("--seed", type=int, action="append", help="只跑指定 seed，可重复")
    parser.add_argument("--out", default=str(SUMMARY_JSON), help="结果 JSON 路径")
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    cases = {**make_cases(args.stack_offset, args.stack_yaw_deg), **COUNT_CASES}
    if args.case:
        cases = {name: cases[name] for name in args.case}
    main(cases=cases, seeds=args.seed, out_json=args.out)
