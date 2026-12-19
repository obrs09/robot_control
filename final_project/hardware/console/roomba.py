"""Roomba 675 OI. One worker owns the UART and decodes checksummed stream frames."""
import math
import os
import struct
import threading
import time

import serial

PORT = os.environ.get("ROOMBA_PORT", "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG00EBJJ-if00-port0")
FIELDS = {7:"B", 8:"B", 9:"B", 10:"B", 11:"B", 12:"B", 13:"B", 14:"B", 15:"B",
          17:"B", 18:"B", 21:"B", 22:"H", 23:"h", 24:"b", 25:"H", 26:"H", 27:"H",
          28:"H", 29:"H", 30:"H", 31:"H", 34:"B", 35:"B", 41:"h", 42:"h", 43:"H",
          44:"H", 45:"B", 46:"H", 47:"H", 48:"H", 49:"H", 50:"H", 51:"H", 52:"B",
          53:"B", 54:"h", 55:"h", 56:"h", 57:"h", 58:"B"}
STREAM = bytes([148, len(FIELDS), *FIELDS])
RESUME_STREAM = bytes([150, 1])
REOPEN_AFTER = 1.5
REOPEN_INTERVAL = 10.
TELEMETRY_TTL = .45
LINK_CONFIRM = .12
# Observed boot outages last 16–42 s. These timers never extend the driving TTL.
BOOT_QUIET = 12.
BOOT_WINDOW = 50.
WAKE_SILENCE = 60.
IDLE_HISTORY = 240.
WAKE_WATCH = 90.
FRAME_SIZE = sum(1+struct.calcsize(">"+fmt) for fmt in FIELDS.values())
MM_PER_TICK = math.pi*72/508.8
WHEEL_SPAN_MM = 235
ZERO = (0, 0)
DIRECTIONS = {"forward":(1, 1), "back":(-1, -1), "left":(-1, 1), "right":(1, -1)}


def wheel_delta(previous, counts):
    """OI 43/44 are wrapping 16-bit counts. Return signed left/right mm."""
    return tuple(((v-o+32768)%65536-32768)*MM_PER_TICK for o,v in zip(previous,counts))


class WheelFeedback:
    """Limit sustained encoder speed. Only manual straight holds get steering trim."""
    WINDOW = .25  # Avoid differentiating individual USB packets or repeated snapshots.
    MAX_LEAD_MM = 25.  # ~6 degrees of encoder yaw. Stop if trim cannot keep up.

    def __init__(self):
        self.anchor = self.velocity = self.period = None
        self.stop()

    def stop(self):
        self.key = None
        self.peak = 0
        self.reduction = self.trim = self.lead = 0.
        self.fault = ""

    def observe(self, stamp, counts):
        # Called once per UART batch, including while stopped. A repeated read
        # of the same frame must not integrate a second time.
        if self.anchor is None:
            self.anchor = stamp, counts
            return
        start, previous = self.anchor
        dt = stamp-start
        if dt <= 0:
            return
        straight = self.key is not None and self.key[0] in ("forward", "back")
        distances = wheel_delta(previous, counts)
        if straight and dt <= TELEMETRY_TTL:
            # Check at each fresh batch, not only at the velocity update rate.
            lead = self.lead + (distances[0]-distances[1])*self.key[1][0]
            if abs(lead) >= self.MAX_LEAD_MM:
                self.fault = "直行左右轮行程差过大，请松开并检查车轮和地面"
        if dt < self.WINDOW:
            return
        self.anchor = stamp, counts
        if dt > TELEMETRY_TTL:
            self.velocity = self.period = None
            return
        self.velocity = tuple(d/dt for d in distances)
        self.period = dt
        if self.key is None or self.fault:
            return
        signs = self.key[1]
        peak = self.peak
        speeds = [v*s for v,s in zip(self.velocity, signs) if s]
        if straight:
            self.lead = lead
            # Distance error restores the original heading. Rate feedback damps it.
            correction = .65*self.lead + .10*(speeds[0]-speeds[1])
            self.trim = max(-.13, min(.13, correction/peak))
        # One common reduction preserves steering on differential commands.
        # Never increase the original wheel request to chase a slow/stalled motor.
        measured = sum(speeds)/2 if straight else max(speeds)
        error = measured-peak
        if abs(error) > 3 and (error > 0 or min(speeds) > 0):
            step = max(-.06, min(.15, .35*error/peak))
            self.reduction = max(0., min(.65, self.reduction+step))

    def command(self, direction, target, stamp, counts):
        if target == ZERO:
            self.stop()
            return ZERO
        peak = max(map(abs, target))
        signs = tuple((v>0)-(v<0) for v in target)
        key = direction, signs
        if key != self.key:
            self.stop()
            self.key = key
            self.anchor = stamp, counts
            self.velocity = self.period = None
        # A new speed on the same hold must not erase heading error or undo
        # a reduction. Compare against the largest target within this window.
        self.peak = peak if stamp == self.anchor[0] else max(self.peak, peak)

        def limited(v, trim):
            if not v:
                return 0
            magnitude = max(1, min(abs(v), round(abs(v)*(1-self.reduction+trim))))
            return magnitude if v>0 else -magnitude
        return limited(target[0], -self.trim), limited(target[1], self.trim)


def frames(buf, discarded=None):
    """Keep incomplete frames and recover sync after noise, echo or a corrupt packet."""
    def skip(count):
        if discarded and count:
            discarded(bytes(buf[:count]))
        del buf[:count]

    while buf:
        start = buf.find(b"\x13")
        if start < 0:
            skip(len(buf))
            return
        if start:
            skip(start)
        if len(buf) < 2:
            return
        if buf[1] != FRAME_SIZE:
            skip(1)
            continue
        length = FRAME_SIZE+3
        if len(buf) < length:
            return
        if sum(buf[:length]) % 256:
            skip(1)
            continue
        values, offset = {}, 2
        for key, fmt in FIELDS.items():
            if buf[offset] != key:
                break
            values[key] = struct.unpack_from(">"+fmt, buf, offset+1)[0]
            offset += 1+struct.calcsize(fmt)
        else:
            del buf[:length]
            if discarded:
                discarded(b"")  # Never join text across an accepted binary frame.
            yield values
            continue
        skip(1)


def wheel_bytes(left, right):
    return struct.pack(">Bhh", 145, right, left)


NEAR_LABELS = ("左", "左前", "左中", "右中", "右前", "右")
NEAR_CLEAR_S = .25
FRONT_MASK = 0x1e


class NearGuard:
    """Trip on the first packet. Only live, consecutive clear frames can re-arm."""
    def __init__(self):
        self.bits = 0
        self.clear_since = None

    def observe(self, bits, stamp):
        if bits:
            self.bits, self.clear_since = bits, None
        elif self.bits:
            if self.clear_since is None:
                self.clear_since = stamp
            elif stamp - self.clear_since >= NEAR_CLEAR_S:
                self.bits, self.clear_since = 0, None


def obstacle(p, direction, recent=0):
    if p[7] & 0x1c: return "驱动轮悬空"
    if any(p[k] for k in (9, 10, 11, 12)): return "悬崖传感器已触发"
    if p[34]: return "底盘正在连接充电座或充电器"
    if p[14] & 0x18: return "驱动轮过流"
    if direction != "back" and p[7] & 3: return "前碰撞条已触发，可后退"
    if direction in ("arc", "follow"):
        if p[13]: return "虚拟墙已触发"
        if p[8]: return "侧墙传感器已触发"
        mask = 0x3f
    elif direction == "forward":
        mask = FRONT_MASK
    else:
        return ""
    current = p[45] & mask
    bits = current or (recent & mask)
    if bits:
        where = "、".join(label for i,label in enumerate(NEAR_LABELS) if bits & (1 << i))
        if not current: return f"近障（{where}）正在确认已清除，请松手"
        if direction == "forward": return f"前方近障（{where}），请松手，确认后方安全后可后退或转向"
        return f"近障（{where}），请检查车头遮挡，清除后重新操作"
    return ""


class Roomba:
    def __init__(self):
        self.lock = threading.RLock()
        self.quit = threading.Event()
        self.packet = {}
        self.near_front, self.near_all = NearGuard(), NearGuard()
        self.stamp = 0
        self.first_batch = self.latest_batch = None
        self.passive = None
        self.direction = None
        self.speed = 0
        self.target_wheels = ZERO
        self.deadline = 0
        # Retain a possibly transmitted nonzero across serial errors and port reopenings.
        self.last_wheels = ZERO
        self.sent_wheels = None
        self.zero_since = None
        self.zero_written_at = None
        self.last_zero_request_s = self.last_zero_write_s = self.last_zero_ack_s = None
        self.last_zero_reason = ""
        self.inhibit = ""
        self.status = "等待串口"
        self.view_until = self.last_valid = self.last_rx = 0.
        self.stream_retries = self.stream_losses = 0
        self.reopens = 0
        self.next_reopen = 0.
        self.port_since = self.idle_since = self.wake_sent = None
        self.boot_at = self.last_reset = self.recovered_at = None
        self.reset_count = 0
        self.discarded_bytes = self.discarded_zero = self.discarded_ff = 0
        self.reset_marker = None
        self.marker_tail = b""
        self.require_rest = False
        self.previous = None
        self.feedback = WheelFeedback()
        self.odom_epoch = 0
        self.x = self.y = self.heading = self.travel = self.center_travel = 0.
        self.thread = threading.Thread(target=self._worker, name="roomba-oi", daemon=True)
        self.thread.start()

    @property
    def zero_pending(self):
        return self.zero_since is not None

    def _require_zero(self):
        if self.last_wheels != ZERO and not self.zero_pending:
            self.zero_since = time.monotonic()
            # Retain the most recent transition even when the whole stop fits between samples.
            self.last_zero_request_s, self.last_zero_reason = self.zero_since, self.inhibit
            self.last_zero_write_s = self.last_zero_ack_s = None

    def drive(self, direction, speed, epoch=None):
        with self.lock:
            if not direction:
                self.direction, self.inhibit = None, ""
                self.deadline = 0
                self._require_zero()
                return not self.zero_pending
            if direction not in DIRECTIONS or type(speed) is not int or not 25 <= speed <= 150:
                raise ValueError("底盘方向或速度无效（25–150 mm/s）")
            if ((epoch is not None or self.stream_losses)
                    and (type(epoch) is not int or epoch != self.odom_epoch)):
                raise ValueError("底盘已重新连接，请松开方向键后重新操作")
            self._request_drive(direction, tuple(v*speed for v in DIRECTIONS[direction]))
            self.speed = speed

    def drive_arc(self, left, right, odom_epoch, expires=None):
        if any(type(v) is not int or abs(v) > 150 for v in (left, right)):
            raise ValueError("圆弧轮速超出限位")
        with self.lock:
            if odom_epoch != self.odom_epoch:
                raise ValueError("底盘里程已重新连接，请重新锁定圆心")
            if expires is not None and (not math.isfinite(expires) or time.monotonic() >= expires):
                raise ValueError("圆弧按压或画面已过期，请松手重新按")
            if (left, right) == ZERO:
                # Mid-route standstill. Do not clear a latched inhibit or start
                # Safe mode while waiting for the next passive zero-speed frame.
                self.direction, self.deadline = None, 0.
                self._require_zero()
                return
            self._request_drive("arc", (left, right))
            if expires is not None:
                self.deadline = min(self.deadline, expires)

    def drive_follow(self, left, right, odom_epoch, expires):
        if any(type(v) is not int or abs(v) > 150 for v in (left, right)) or left+right < 0:
            raise ValueError("跟随轮速超出限位")
        with self.lock:
            now = time.monotonic()
            if (odom_epoch != self.odom_epoch or not self._online(now)
                    or not math.isfinite(expires) or expires <= now):
                raise ValueError("跟随授权、观测或底盘里程已过期")
            reason = self.inhibit or self._obstacle("follow")
            if reason:
                raise ValueError(reason)
            if (left, right) == ZERO:
                # A normal spacing stop still needs a subsequent Passive, zero-speed frame.
                self.direction, self.deadline = None, 0.
                self._require_zero()
            elif not self.zero_pending:
                self._request_drive("follow", (left, right))
                self.deadline = min(self.deadline, expires)

    def _online(self, now):
        # Several packets in one USB read are still only one arrival.
        return (not self.require_rest and self._continuous(now))

    def _continuous(self, now):
        return (self.passive is not None and self.first_batch is not None
                and self.latest_batch-self.first_batch >= LINK_CONFIRM
                and 0 <= now-self.stamp <= TELEMETRY_TTL)

    def _booting(self, now):
        return self.boot_at is not None and now-self.boot_at < BOOT_WINDOW

    def _link_state(self, now):
        if self.port_since is None:
            return "port_down"
        watching = self.wake_sent is not None and now-self.wake_sent < WAKE_WATCH
        if self._online(now):
            return "observing" if watching else "online"
        if self._booting(now):
            return "rebooting"
        if self.stamp and now-self.stamp <= TELEMETRY_TTL:
            return "confirming"
        if watching:
            return "waking"
        if self.last_rx and now-self.last_rx < TELEMETRY_TTL:
            return "non_telemetry"
        if now-max(self.port_since, self.last_rx, self.last_valid) >= WAKE_SILENCE:
            if (self.idle_since is not None and self.last_valid-self.idle_since >= IDLE_HISTORY
                    and not self.packet.get(34) and self.boot_at is None):
                return "sleep_suspected"
            return "silent"
        return "reconnecting" if self.last_valid else "waiting"

    def _button_allowed(self, state):
        if (self.direction or self.last_wheels != ZERO or self.zero_pending
                or self.packet.get(41) or self.packet.get(42)):
            return False
        if state == "online":
            return True
        return (state in ("silent", "sleep_suspected") and not self.packet.get(34)
                and self.port_since is not None)

    def authorize_button(self, wake, *, commit=False):
        # Read live UART state again just before the irreversible Bluetooth write.
        with self.lock:
            now = time.monotonic()
            state = self._link_state(now)
            if not self._button_allowed(state) or wake != (state != "online"):
                raise ValueError("车身状态已变化或暂不允许按键，请核对底盘状态")
            if wake and commit:
                self.wake_sent = now

    def _discarded(self, data):
        if not data:
            self.marker_tail = b""
            return
        joined = self.marker_tail + data
        self.discarded_bytes += len(data)
        self.discarded_zero += data.count(0)
        self.discarded_ff += data.count(255)
        # Keep only an incomplete signature, never a boot log or device identifier.
        markers = (b"Soft reset!", b"iRobotBoot")
        self.marker_tail = next((joined[-n:] for n in range(min(len(joined),10),0,-1)
                                 if any(m.startswith(joined[-n:]) for m in markers)), b"")
        if not any(m in joined for m in markers):
            return
        self.marker_tail = b""
        with self.lock:
            now = time.monotonic()
            if self._booting(now) and now-self.boot_at < 5:
                return
            self.last_reset = self.boot_at = now
            self.recovered_at = None
            self.reset_count += 1
            self.reset_marker = "soft_reset" if markers[0] in joined else "boot_banner"
            self.wake_sent = self.idle_since = None
            self.require_rest = True
            self._lost_stream()
            if self.direction or self.last_wheels != ZERO:
                self.inhibit = "车身已重启，请松开后重新操作"
            self.direction, self.deadline = None, 0.
            self.zero_written_at = None
            self._require_zero()

    def _obstacle(self, direction):
        recent = self.near_front if direction == "forward" else self.near_all
        return obstacle(self.packet, direction, recent.bits)

    def _request_drive(self, direction, wheels):
        with self.lock:
            if self.zero_pending:
                raise ValueError("底盘停车尚未确认，正在等待零轮速遥测")
            now = time.monotonic()
            if not self._online(now):
                raise ValueError("等待底盘连续回包，暂时不能行驶")
            if self.direction and now >= self.deadline:
                self.direction = None
                self.inhibit = "方向指令超时，请松开后再操作"
                self._require_zero()
            reason = self.inhibit or self._obstacle(direction)
            if reason: raise ValueError(reason)
            self.direction, self.target_wheels = direction, wheels
            self.deadline = now+.52

    def _write_wheels(self, uart, wheels, suffix=b""):
        # Only the UART thread writes. A failed/short write cannot acknowledge a stop.
        with self.lock:
            data = wheel_bytes(*wheels) + suffix
            if wheels != ZERO:
                self.last_wheels = wheels
                self.zero_written_at = None
            else:
                self.feedback.stop()
                self._require_zero()
            try:
                if uart.write(data) != len(data):
                    raise serial.SerialException("Incomplete wheel command")
            except (OSError, serial.SerialException):
                self.sent_wheels = None
                self._require_zero()
                self.zero_written_at = None
                raise
            self.sent_wheels = wheels
            if wheels == ZERO:
                self.last_wheels = ZERO
                if self.zero_pending:
                    self.zero_written_at = time.monotonic()
                    if self.last_zero_write_s is None:
                        self.last_zero_write_s = self.zero_written_at

    def _odometry(self, p):
        counts = (p[43], p[44])
        if self.previous is not None:
            left, right = wheel_delta(self.previous, counts)
            distance = (right+left)/2
            angle = (right-left)/WHEEL_SPAN_MM
            self.x += distance*math.cos(self.heading+angle/2)
            self.y += distance*math.sin(self.heading+angle/2)
            self.heading += angle
            self.travel += (abs(left)+abs(right))/2
            self.center_travel += abs(distance)
        self.previous = counts

    def _run_port(self, uart):
        buf = bytearray()
        last_begin, safe_sent, request_time = -10., False, 0.
        with self.lock:
            if self.port_since is None:
                self.port_since = time.monotonic()
            self.marker_tail = b""
            if self.stamp or not self.odom_epoch:
                self.odom_epoch += 1
            self.previous = self.passive = self.direction = None
            self.feedback = WheelFeedback()
            self.first_batch = self.latest_batch = None
            self.stamp = 0
            self.inhibit = ""
            self.zero_written_at = None
        while not self.quit.is_set():
            now = time.monotonic()
            with self.lock:
                stale = not self.stamp or now-self.stamp > TELEMETRY_TTL
                if stale and self.direction:
                    self.inhibit, self.direction = "底盘数据中断，请松开再操作", None
                if stale and self.stamp:
                    self._lost_stream()
                if self.zero_pending and (self.zero_written_at is None or now-self.zero_written_at >= .20):
                    self._write_wheels(uart, ZERO, bytes([128]))
                    safe_sent = False
                elif (stale or self.direction is None or now>=self.deadline) and self.last_wheels != ZERO:
                    self._write_wheels(uart, ZERO)
                if self.direction and now>=self.deadline:
                    self.direction = None
                    self.inhibit = "方向指令超时，请松开后再操作"
                # Repeating the handshake on the same silent FTDI handle may
                # never produce a byte. Reopen only at rest, once per backoff.
                booting = self._booting(now)
                if (stale and not booting and self.last_valid and now-self.last_valid >= REOPEN_AFTER
                        and now >= self.next_reopen and not self.zero_pending
                        and self.last_wheels == ZERO and now < self.view_until):
                    self.reopens += 1
                    self.next_reopen = now+REOPEN_INTERVAL
                    return
                reconnect = (stale and now-last_begin > 2.
                             and (not booting or now-self.boot_at >= BOOT_QUIET))
                if reconnect:
                    self.stream_retries += 1
                    self.passive = self.previous = None
                    self.stamp = 0
                    self.status = "等待 Roomba 回包" if not self.last_valid else "车身数据中断，正在重连"
            if reconnect:
                self._write_wheels(uart, ZERO, bytes([150,0,128]))
                if self.quit.wait(.10): break
                # The last bytes before a timeout can contain the boot banner.
                # Drain stale frames for diagnosis only, never use them to authorize motion.
                waiting = uart.in_waiting
                if waiting:
                    buf.extend(uart.read(waiting))
                    self.last_rx = time.monotonic()
                for _ in frames(buf, self._discarded):
                    pass
                buf.clear()
                if self.boot_at is not None and time.monotonic()-self.boot_at < BOOT_QUIET:
                    continue
                self._write_stream(uart, STREAM+RESUME_STREAM)
                last_begin, safe_sent = time.monotonic(), False
            waiting = uart.in_waiting
            if waiting > 10*(FRAME_SIZE+3):
                # A delayed reader cannot date buffered safety flags. Discard and re-arm from fresh packets.
                with self.lock:
                    self._write_wheels(uart, ZERO)
                    if self.direction: self.inhibit = "底盘数据积压，请松开再操作"
                    self.direction = None
                    self._lost_stream()
                buf.clear()
                uart.reset_input_buffer()
                continue
            read_started = time.monotonic()
            received = uart.read(max(1,waiting))
            if received:
                self.last_rx = time.monotonic()
                buf.extend(received)
            for p in frames(buf, self._discarded):
                if not 5000 <= p[22] <= 22000 or p[35] not in (1,2,3):
                    continue
                with self.lock:
                    if self.require_rest:
                        if (p[35] not in (1,2) or p[41] or p[42]
                                or self.passive is not None and p[35]!=self.passive):
                            self.first_batch = self.latest_batch = None
                            self.passive = self.previous = None
                            self.stamp = 0
                            continue
                        safe_sent = False
                    if self.passive is None:
                        if p[35] not in (1,2): continue
                        self.passive = p[35]
                    if self.stamp and time.monotonic()-self.stamp > TELEMETRY_TTL:
                        self._lost_stream()
                        if self.direction:
                            self.inhibit, self.direction = "底盘数据中断，请松开再操作", None
                            self._write_wheels(uart, ZERO)
                        continue
                    if self.first_batch is None:
                        self.idle_since = None
                    self._odometry(p)
                    self.packet, self.stamp = p,time.monotonic()
                    self.near_front.observe(p[45] & FRONT_MASK, read_started)
                    self.near_all.observe(p[45] & 0x3f, read_started)
                    if self.first_batch is None:
                        self.first_batch = read_started
                    self.latest_batch = read_started
                    self.last_valid = self.stamp
                    if self.require_rest and self._continuous(self.stamp):
                        self.require_rest = False
                    if p[34] or p[41] or p[42] or p[35]!=self.passive or self.direction:
                        self.idle_since = None
                    elif self.idle_since is None:
                        self.idle_since = self.stamp
                    if self.boot_at is not None and self._online(self.stamp):
                        self.recovered_at = self.stamp
                        self.boot_at = None
                    self.status = "已连接" if self._online(self.stamp) else "正在确认连续回包"
                    # A host-side write alone says nothing about a disconnected OI cable.
                    # Wait for a subsequent valid passive packet reporting BOTH requested wheels zero.
                    if (self.zero_written_at is not None and read_started >= self.zero_written_at
                            and p[35] == self.passive and p[41] == p[42] == 0):
                        self.last_zero_ack_s = self.stamp
                        self.zero_since = None
                        self.zero_written_at = None
                    if self.direction:
                        reason = self._obstacle(self.direction)
                        if safe_sent and self.last_wheels != ZERO and p[35] != self.passive+1:
                            reason = "底盘已退出 Safe 模式"
                        if reason:
                            self.inhibit, self.direction = reason,None
                            self._write_wheels(uart, ZERO)
            with self.lock:
                now = time.monotonic()
                if self.stamp and self.previous is not None:
                    self.feedback.observe(self.stamp, self.previous)
                if self.feedback.fault and self.direction:
                    self.inhibit, self.direction = self.feedback.fault, None
                if self.zero_pending or self.direction is None or now>=self.deadline or not self._online(now):
                    if self.last_wheels != ZERO: self._write_wheels(uart, ZERO)
                    if safe_sent:
                        # Return control to Roomba after release (passive still reports sensors).
                        uart.write(bytes([128]))
                        safe_sent = False
                    continue
                if not safe_sent:
                    uart.write(bytes([131]))  # Safe only. This 675 reports Passive/Safe as 2/3.
                    request_time, safe_sent = now,True
                    continue
                if self.packet[35] != self.passive+1 or self.stamp <= request_time:
                    if now-request_time>.35:
                        self.inhibit, self.direction = "未确认 Safe 模式，请松开再操作",None
                    continue
                wheels = self.feedback.command(self.direction, self.target_wheels, self.stamp, self.previous)
                if wheels != self.last_wheels:
                    self._write_wheels(uart, wheels)

    @staticmethod
    def _write_stream(uart, data):
        if uart.write(data) != len(data):
            raise serial.SerialException("Incomplete stream command")

    def _lost_stream(self):
        self.near_front.clear_since = self.near_all.clear_since = None
        # One discontinuity invalidates one odometry reference, regardless of retry count.
        if self.stamp:
            self.odom_epoch += 1
            self.stream_losses += 1
        self.require_rest = True
        self.feedback = WheelFeedback()
        self.previous = self.passive = None
        self.first_batch = self.latest_batch = None
        self.stamp = 0
        self.status = "车身数据中断，正在重连"

    def _worker(self):
        while not self.quit.is_set():
            try:
                with serial.Serial(PORT,115200,timeout=.025,write_timeout=.1,exclusive=True) as uart:
                    try:
                        self._run_port(uart)
                    finally:
                        self._write_wheels(uart, ZERO, bytes([150,0,128]))
            except (OSError,serial.SerialException) as exc:
                with self.lock:
                    self._lost_stream()
                    self.port_since = self.idle_since = None
                    self.status = "串口未连接或已占用"
                    self.stamp, self.direction, self.passive = 0,None,None
                self.quit.wait(2)

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            age = now-self.stamp
            p = self.packet
            state = self._link_state(now)
            info = {"online":self._online(now), "status":self.status, "guard":self.inhibit,
                    "link_state":state, "reset_count":self.reset_count,
                    "reset_marker":self.reset_marker, "discarded_bytes":self.discarded_bytes,
                    "discarded_zero":self.discarded_zero, "discarded_ff":self.discarded_ff,
                    "last_reset_s":self.last_reset, "recovered_s":self.recovered_at,
                    "wake_sent_s":self.wake_sent,
                    "wake_allowed":state != "online" and self._button_allowed(state),
                    "wake_wait_s":(max(0, math.ceil(WAKE_SILENCE-(now-max(self.port_since,self.last_rx,self.last_valid))))
                                   if state in ("waiting","reconnecting") else None),
                    "watch_left_s":(max(0, math.ceil(WAKE_WATCH-(now-self.wake_sent)))
                                    if state in ("waking","observing") else None),
                    "clean_allowed":state == "online" and self._button_allowed(state),
                    "confirming":bool(self.stamp and age<=TELEMETRY_TTL and not self._online(now)),
                    "last_valid_ms":round((now-self.last_valid)*1000) if self.last_valid else None,
                    "last_rx_ms":round((now-self.last_rx)*1000) if self.last_rx else None,
                    "stream_losses":self.stream_losses,
                    "stream_retries":self.stream_retries, "serial_reopens":self.reopens,
                    "age_ms":round(age*1000) if self.stamp else None, "direction":self.direction,
                    "passive_mode":self.passive, "zero_pending":self.zero_pending,
                    "last_zero_request_s":self.last_zero_request_s, "last_zero_write_s":self.last_zero_write_s,
                    "last_zero_ack_s":self.last_zero_ack_s, "last_zero_reason":self.last_zero_reason,
                    "stop_unconfirmed":self.zero_pending and
                        (not self.stamp or age>=.5 or now-self.zero_since>=.5)}
            if self.zero_pending:
                info["guard"] = "底盘停车尚未确认，正在等待零轮速遥测"
            if not info["online"]: return info
            info.update(odom_epoch=self.odom_epoch, odom_stamp=self.stamp,
                        arc_guard=self._obstacle("arc"), follow_guard=self.inhibit or self._obstacle("follow"),
                        mode=p[35],bump=p[7],wall=p[8],cliff=[p[i] for i in range(9,13)],
                        virtual_wall=p[13],overcurrent=p[14],dirt=p[15],ir=[p[17],p[52],p[53]],
                        buttons=p[18],charge_state=p[21],volts=p[22]/1000,ma=p[23],battery_c=p[24],
                        charge_mah=p[25],capacity_mah=p[26],
                        percent=min(100,round(100*p[25]/p[26])) if p[26] else None,charger=p[34],
                        wall_signal=p[27],cliff_signals=[p[i] for i in range(28,32)],
                        encoders=[p[43],p[44]],requested_wheels=[p[42],p[41]],near=p[45],
                        target_wheels=list(self.target_wheels if self.direction else ZERO),
                        sent_wheels=list(self.sent_wheels) if self.sent_wheels is not None else None,
                        encoder_mm_s=([round(v,1) for v in self.feedback.velocity]
                                      if self.feedback.velocity is not None else None),
                        velocity_window_ms=round(self.feedback.period*1000) if self.feedback.period else None,
                        center_travel_mm=round(self.center_travel),
                        near_signals=[p[i] for i in range(46,52)],motor_ma=[p[i] for i in range(54,58)],
                        stasis=p[58],odom_mm=[round(self.x),round(self.y)],
                        heading_deg=round((math.degrees(self.heading)+180)%360-180,1),
                        travel_mm=round(self.travel),forward_guard=self._obstacle("forward"),
                        turn_guard=self._obstacle("left"),back_guard=self._obstacle("back"))
            return info

    def close(self):
        self.quit.set()
        self.thread.join(timeout=3)
