"""上次在 Roomba 675 上运行的 50 厘米直行测试。直接在树莓派运行会驱动车轮。"""
import math, signal, struct, time
import serial
port = '/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG00EBJJ-if00-port0'
# Mode, bump/drop, four cliffs, charging source, light bumper, voltage, encoders, wheel commands.
packet_ids = (35, 7, 9, 10, 11, 12, 34, 45, 22, 43, 44, 41, 42)
field_sizes = (1,) * 8 + (2,) * 5
sensor_layout = struct.Struct('>8B3H2h')
payload_size = len(packet_ids) + sensor_layout.size
mm_per_count = math.pi * 72 / 508.8
stop_command = struct.pack('>Bhh', 145, 0, 0)

def interrupt(*args):
    raise RuntimeError('local timeout or interrupted')

def main():
    for signal_id in (signal.SIGALRM, signal.SIGHUP, signal.SIGTERM):
        signal.signal(signal_id, interrupt)
    with serial.Serial(port, 115200, timeout=0.025, write_timeout=0.08, exclusive=True) as uart:

        def sample():
            deadline = time.monotonic() + 0.16
            while time.monotonic() < deadline:
                if uart.read(1) != bytes([19]) or uart.read(1) != bytes([payload_size]):
                    continue
                packet = uart.read(payload_size + 1)
                if len(packet) != payload_size + 1 or (19 + payload_size + sum(packet)) % 256:
                    continue
                data = bytearray()
                offset = 0
                for packet_id, field_size in zip(packet_ids, field_sizes):
                    if packet[offset] != packet_id:
                        break
                    data.extend(packet[offset + 1:offset + 1 + field_size])
                    offset += 1 + field_size
                else:
                    return sensor_layout.unpack(data)
            raise RuntimeError('no valid fresh sensor frame')

        def start_stream(opcode, mode):
            uart.write(bytes([opcode]))
            time.sleep(0.15)
            uart.reset_input_buffer()
            uart.write(bytes([148, len(packet_ids), *packet_ids]))
            uart.write(bytes([150, 1]))
            before = None
            until = time.monotonic() + 2
            while time.monotonic() < until:
                try:
                    state = sample()
                except RuntimeError:
                    continue
                if state[0] != mode or any(state[1:8]) or any(state[11:]):
                    raise RuntimeError('preflight flags ' + str(state))
                if before != state[9:11]:
                    before = state[9:11]
                    since = time.monotonic()
                elif time.monotonic() - since > 0.15:
                    return before
            raise RuntimeError('no stable data for mode ' + str(mode))

        def travel(state):
            # Encoder differences wrap at 65536. Convert each wheel's increment to millimetres.
            counts = [(current - initial + 32768) % 65536 - 32768 for current, initial in zip(state[9:11], initial_counts)]
            return [x * mm_per_count for x in counts]
        try:
            print('WAITING_FOR_ROBOT', flush=True)
            wait_until = time.monotonic() + 125
            while time.monotonic() < wait_until:
                uart.write(bytes([128]))
                time.sleep(0.16)
                uart.reset_input_buffer()
                uart.write(bytes([142, 35]))
                if uart.read(1) == bytes([2]):
                    break
                time.sleep(0.65)
            else:
                raise RuntimeError('robot did not wake')
            print('ROBOT_AWAKE', flush=True)
            start_stream(128, 2)
            uart.write(bytes([150, 0]))
            time.sleep(0.05)
            # This 675 reports Safe as 3 and Passive as 2. A stationary wheel-drop test verified both values.
            initial_counts = start_stream(131, 3)
            print('BASE', initial_counts, flush=True)
            began = time.monotonic()
            last_command_time = began - 1
            last = progress_check_time = began
            last_check_left_mm = last_check_right_mm = integral = 0
            frames = 0
            reason = 'distance reached'
            marks = []
            next_marker_mm = 100
            signal.setitimer(signal.ITIMER_REAL, 13.0)
            try:
                while True:
                    state = sample()
                    if state[0] != 3 or any(state[1:8]) or uart.in_waiting > 320:
                        raise RuntimeError('safety flags or stale stream ' + str(state))
                    if not all((0 <= v <= 112 for v in state[11:])):
                        raise RuntimeError('unexpected wheel command')
                    now = time.monotonic()
                    left_mm, right_mm = travel(state)
                    center_mm = (left_mm + right_mm) / 2
                    wheel_difference_mm = left_mm - right_mm
                    frames += 1
                    if min(left_mm, right_mm) < -4 or abs(wheel_difference_mm) > 45 or max(left_mm, right_mm) > 533:
                        raise RuntimeError('wheel travel guard')
                    if center_mm >= next_marker_mm:
                        marks.append(round(center_mm, 1))
                        next_marker_mm += 100
                    # Allow about 2 mm for rolling to a stop after the zero-speed command.
                    if center_mm >= 498:
                        break
                    if now - progress_check_time >= 0.78:
                        if min(left_mm - last_check_left_mm, right_mm - last_check_right_mm) < 2:
                            raise RuntimeError('wheel stalled')
                        progress_check_time, last_check_left_mm, last_check_right_mm = (now, left_mm, right_mm)
                    integral = max(-32, min(32, integral + wheel_difference_mm * (now - last)))
                    last = now
                    base_speed = min(75, 38 + 0.9 * max(0, center_mm), 21 + 0.5 * (500 - center_mm))
                    # When the left wheel leads, reduce its target speed and increase the right wheel's.
                    speed_correction = max(-0.43 * base_speed, min(0.43 * base_speed, 1.15 * wheel_difference_mm + 0.38 * integral))
                    if now - last_command_time >= 0.05:
                        # Drive Direct (145) takes the right wheel first, then the left, in signed mm/s.
                        uart.write(struct.pack('>Bhh', 145, round(base_speed + speed_correction), round(base_speed - speed_correction)))
                        last_command_time = now
            except Exception as exc:
                reason = str(exc)
            finally:
                uart.write(stop_command)
                signal.setitimer(signal.ITIMER_REAL, 0)
            stop = time.monotonic()
            uart.write(stop_command)
            previous = None
            parked = False
            while time.monotonic() - stop < 1.4:
                state = sample()
                if any(state[11:]):
                    uart.write(stop_command)
                    previous = None
                elif state[9:11] != previous:
                    previous = state[9:11]
                    since = time.monotonic()
                elif time.monotonic() - since >= 0.26:
                    parked = True
                    break
            print('RESULT', reason, 'seconds', round(stop - began, 2), 'frames', frames, 'marks_mm', marks, flush=True)
            print('END', state[9:11], 'mm', travel(state), 'wheel_requests', state[11:], 'parked', parked, 'flags', state[1:8], flush=True)
        except Exception as exc:
            print('TEST_ERROR', str(exc), flush=True)
        finally:
            uart.write(stop_command)
            uart.write(bytes([150, 0, 173]))
            uart.flush()
if __name__ == '__main__':
    main()
