"""Best-effort zero outputs after a service exits, even after an abnormal termination."""
import fcntl
import logging
import os
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from pathlib import Path

import lgpio
import serial
from roomba import PORT, wheel_bytes


@contextmanager
def attempt(label):
    try: yield
    except Exception as e: logging.warning("%s: %s",label,e)


def stop_base():
    with serial.Serial(PORT,115200,write_timeout=.15,exclusive=True) as port:
        data = wheel_bytes(0,0)+bytes([150,0,128])
        if port.write(data) != len(data):
            raise OSError("Incomplete wheel stop")
        port.flush()


def stop_lift():
    handle = lgpio.gpiochip_open(0)
    try:
        lgpio.group_claim_output(handle,[23,24],[0,0])
        lgpio.group_write(handle,23,0)
        if lgpio.gpio_read(handle,23) != 0:
            raise OSError("Lift PWM still high")
    finally:
        lgpio.gpiochip_close(handle)


def stop_light():
    for chip in Path("/sys/class/pwm").glob("pwmchip*"):
        if "fe20c000.pwm" in str(chip.resolve()):
            for n in (0,1):
                with attempt(f"light PWM{n}"):
                    enable = chip/f"pwm{n}/enable"
                    enable.write_text("0")
                    if enable.read_text().strip() != "0":
                        raise OSError("PWM still enabled")


def stop_camera():
    lockfile = Path("/run/user")/str(os.getuid())/"waveshare-camera.lock"
    with lockfile.open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        fd=lgpio.i2c_open(1,0x40)
        try:
            for reg in (9,13):
                with attempt(f"camera FULL_OFF register {reg}"):
                    lgpio.i2c_write_byte_data(fd,reg,0x10)
                    value = lgpio.i2c_read_byte_data(fd,reg)
                    if value < 0 or not value & 0x10:
                        raise OSError("FULL_OFF not confirmed")
        finally: lgpio.i2c_close(fd)


def guarded_stop(operation):
    with attempt(operation.__name__):
        operation()


def main():
    # A wedged serial drain or I²C bus must not hold up the other stop attempts.
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(guarded_stop, (stop_lift, stop_base, stop_light, stop_camera)))


if __name__ == "__main__":
    main()
