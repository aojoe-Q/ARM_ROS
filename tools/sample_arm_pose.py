#!/usr/bin/env python3
"""Record one stationary calibration pose from read-only STM32 telemetry."""

import argparse
import csv
import os
from pathlib import Path
from statistics import median
import subprocess
import tempfile

from read_state import read_state


def main():
    parser = argparse.ArgumentParser(description="从串口只读采样一个六轴标定姿态。")
    parser.add_argument("axis", type=int, choices=range(1, 7), help="轴号 1～6")
    parser.add_argument("pose", type=str.upper, choices=("A", "B", "C"), help="姿态编号")
    parser.add_argument("--port", default=os.environ.get("ARM_DEVICE"),
                        help="串口设备路径，默认读取 ARM_DEVICE")
    parser.add_argument("--output-dir", type=Path, default=Path.home() / "arm_logs" / "arm_cal",
                        help="CSV 保存目录")
    args = parser.parse_args()

    if not args.port:
        parser.error("请先设置 ARM_DEVICE，或用 --port 指定串口路径。")
    port = Path(args.port).expanduser().absolute()
    if not port.is_char_device() or not os.access(port, os.R_OK | os.W_OK):
        parser.exit(1, f"设备不存在或无读写权限：{port}\n")

    if subprocess.run(["fuser", "-s", str(port)], stderr=subprocess.DEVNULL).returncode == 0:
        parser.exit(1, f"串口 {port} 正被占用。请在 ROS launch 或监视脚本的终端按 Ctrl+C，"
                    "用 fuser -v 检查释放后重试。\n")

    axis = f"J{args.axis}"
    output_dir = args.output_dir.expanduser()
    try:
        output_dir.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
            dir=output_dir, prefix=f"{axis}_{args.pose}_", suffix=".csv", delete=False
        ) as log:
            path = Path(log.name)
        print(f"CSV {path}", flush=True)
        if read_state(str(port), 3.0, path, exclusive=True) != 0:
            parser.exit(1, "3 秒内未收到状态帧，请检查串口和固件后重采。\n")
        with path.open(newline="") as log:
            rows = list(csv.DictReader(log))
    except OSError as error:
        parser.exit(1, f"采样失败：{error}\n")

    if not rows or any(
        int(row["fault"], 16) != 0
        or not (int(row["flags"], 16) & 1)
        or int(row["feedback"], 16) != 0x7f
        or int(row[f"{axis}_age_ms"]) > 100
        for row in rows
    ):
        parser.exit(1, "采样为空或出现故障、未就绪或过期反馈，请检查后重采。\n")

    values = [float(row[f"{axis}_rad"]) for row in rows]
    print(f"{axis} {args.pose}  q_mcu={median(values):+.6f} rad  "
          f"峰峰值={max(values) - min(values):.6f} rad  样本数={len(values)}")


if __name__ == "__main__":
    main()
