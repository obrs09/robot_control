"""Read a classic Roomba's Open Interface, or run one short supervised wheel test."""

import argparse
import struct
import sys
import time
from typing import NamedTuple

import serial


# OI packet numbers in wire order: mode, bump/drop, four cliffs, charger,
# battery voltage (mV), left encoder, right encoder.
PACKETS = (35, 7, 9, 10, 11, 12, 34, 22, 43, 44)
RESPONSE = struct.Struct(">7B3H")
START, SAFE, DRIVE_DIRECT, QUERY_LIST, STOP_OI = 128, 131, 145, 149, 173
MODE_PASSIVE, MODE_SAFE = 1, 2
WHEEL_SPEEDS = {  # (left, right), mm/s
    "forward": (50, 50),
    "reverse": (-50, -50),
    "left": (-50, 50),
    "right": (50, -50),
}


class State(NamedTuple):
    mode: int
    bump_drop: int
    cliff_left: int
    cliff_front_left: int
    cliff_front_right: int
    cliff_right: int
    charger: int
    battery_mv: int
    left_encoder: int
    right_encoder: int


def read_state(port):
    port.write(bytes([QUERY_LIST, len(PACKETS), *PACKETS]))
    data = port.read(RESPONSE.size)
    if len(data) != RESPONSE.size:
        raise RuntimeError("底盘状态回复不完整。检查唤醒状态、线序、串口设备及波特率。")
    return State(*RESPONSE.unpack(data))


def check_motion(state, expected_mode):
    if state.mode != expected_mode:
        raise RuntimeError(f"底盘模式 {state.mode} 与预期 {expected_mode} 不符。")
    if any((state.bump_drop, state.cliff_left, state.cliff_front_left,
            state.cliff_front_right, state.cliff_right, state.charger)):
        raise RuntimeError("碰撞、落轮、悬崖或充电输入有效。请检查机器及地面。")


def set_wheels(port, left, right):
    port.write(struct.pack(">Bhh", DRIVE_DIRECT, right, left))


def show(state):
    print(f"模式={state.mode}  电池={state.battery_mv / 1000:.2f} V  "
          f"左轮计数={state.left_encoder}  右轮计数={state.right_encoder}")


def run(port, motion):
    port.reset_input_buffer()
    port.write(bytes([START]))
    time.sleep(0.10)
    initial = read_state(port)
    if initial.mode != MODE_PASSIVE:
        raise RuntimeError("未确认底盘进入 Passive 模式。")
    try:
        show(initial)
        if not motion:
            return
        check_motion(initial, MODE_PASSIVE)
        try:
            port.write(bytes([SAFE]))
            time.sleep(0.05)
            check_motion(read_state(port), MODE_SAFE)
            set_wheels(port, *WHEEL_SPEEDS[motion])
            end = time.monotonic() + 0.5
            while time.monotonic() < end:
                check_motion(read_state(port), MODE_SAFE)
                time.sleep(0.025)
        finally:
            set_wheels(port, 0, 0)
        time.sleep(0.10)
        show(read_state(port))
    finally:
        port.write(bytes([STOP_OI]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="例如 /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, choices=(115200, 19200), default=115200)
    parser.add_argument("--move", choices=WHEEL_SPEEDS, help="选填，低速点动约半秒")
    args = parser.parse_args()
    try:
        with serial.Serial(args.port, args.baud, timeout=0.25,
                           write_timeout=0.25, exclusive=True) as port:
            run(port, args.move)
    except (OSError, RuntimeError) as error:
        print(f"测试中止：{error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
