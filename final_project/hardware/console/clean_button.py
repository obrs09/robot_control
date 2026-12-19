"""A manually requested CLEAN press on one locally configured SwitchBot Bot."""
import json
import logging
import math
import re
import threading
import time
from contextlib import ExitStack, contextmanager, suppress
from pathlib import Path

from output_worker import Busy


CONFIG = Path.home() / ".config/lighting-console/switchbot.json"
BLUEZ = "org.bluez"
PROPS = "org.freedesktop.DBus.Properties"
ADAPTER = "/org/bluez/hci0"
DEVICE = "org.bluez.Device1"
SERVICE = "org.bluez.GattService1"
CHAR = "org.bluez.GattCharacteristic1"
BOT_SERVICE = "cba20d00-224d-11e6-9fb8-0002a5d5c51b"
WRITE = "cba20002-224d-11e6-9fb8-0002a5d5c51b"
NOTIFY = "cba20003-224d-11e6-9fb8-0002a5d5c51b"
INFO = bytes.fromhex("5702")
PRESS = bytes.fromhex("570100")
COOLDOWN = 5.


class BotError(RuntimeError):
    pass


class BotRefused(BotError):
    pass


def configured_address(path):
    try:
        address = json.loads(path.read_text(encoding="utf-8"))["address"]
        if isinstance(address, str) and re.fullmatch(r"(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}", address):
            return address.upper()
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return None


def characteristics(objects, device):
    services = {path for path, interfaces in objects.items()
                if interfaces.get(SERVICE, {}).get("Device") == device
                and interfaces[SERVICE].get("UUID") == BOT_SERVICE}
    found = {props["UUID"]: (path, props["Flags"]) for path, interfaces in objects.items()
             if (props := interfaces.get(CHAR)) and props.get("Service") in services}
    if len(services) != 1 or WRITE not in found or NOTIFY not in found:
        raise BotError("选中的 SwitchBot 没有按键服务")
    write_path, flags = found[WRITE]
    notify_path, notify_flags = found[NOTIFY]
    if not {"notify", "indicate"}.intersection(notify_flags) or not {"write", "write-without-response"}.intersection(flags):
        raise BotError("选中的 SwitchBot 不支持按键通信")
    return write_path, notify_path, "request" if "write" in flags else "command"


@contextmanager
def connect_bot(address):
    # Optional Pi system packages. Viewing the console never opens Bluetooth.
    try:
        import dbus
        from dbus.mainloop.glib import DBusGMainLoop
        from gi.repository import GLib
    except ImportError as exc:
        raise BotError("树莓派缺少蓝牙组件 python3-dbus 或 python3-gi") from exc

    ctx = GLib.MainContext.default()

    def wait(check, seconds, message):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            for _ in range(32):
                if not ctx.pending():
                    break
                ctx.iteration(False)
            value = check()
            if value:
                return value
            time.sleep(.05)
        raise BotError(message)

    def cleanup(method):
        with suppress(dbus.DBusException):
            method(timeout=2)

    with ExitStack() as stack:
        bus = dbus.SystemBus(private=True, mainloop=DBusGMainLoop())
        stack.callback(bus.close)

        def interface(path, name):
            return dbus.Interface(bus.get_object(BLUEZ, path, introspect=False), name)

        manager = interface("/", "org.freedesktop.DBus.ObjectManager")
        adapter = interface(ADAPTER, "org.bluez.Adapter1")
        device_path = ADAPTER + "/dev_" + address.replace(":", "_")
        device = interface(device_path, DEVICE)
        adapter.SetDiscoveryFilter(dbus.Dictionary({"Transport": dbus.String("le")}, signature="sv"), timeout=3)
        adapter.StartDiscovery(timeout=4)
        try:
            def target():
                objects = manager.GetManagedObjects(timeout=3)
                props = objects.get(device_path, {}).get(DEVICE, {})
                return props if props.get("Address") == address else None

            props = wait(target, 6, "找不到已绑定的 SwitchBot，请检查距离和电量")
            if props.get("Connected"):
                raise BotError("SwitchBot 蓝牙连接已占用，请稍后再试")
            stack.callback(cleanup, device.Disconnect)
            device.Connect(timeout=12)
        finally:
            cleanup(adapter.StopDiscovery)

        properties = interface(device_path, PROPS)
        wait(lambda: properties.Get(DEVICE, "ServicesResolved", timeout=3), 6, "等待 SwitchBot 蓝牙服务超时")
        write_path, notify_path, write_type = characteristics(manager.GetManagedObjects(timeout=3), device_path)
        writer = interface(write_path, CHAR)
        reader = interface(notify_path, CHAR)
        messages = []

        def notified(iface, changes, invalid):
            if iface == CHAR and changes.get("Value"):
                messages.append(bytes(changes["Value"]))

        signal = bus.add_signal_receiver(notified, signal_name="PropertiesChanged", dbus_interface=PROPS,
                                         bus_name=BLUEZ, path=notify_path)
        stack.callback(signal.remove)
        reader.StartNotify(timeout=4)
        stack.callback(cleanup, reader.StopNotify)

        def exchange(payload, commit=None):
            messages.clear()
            errors = []
            data = dbus.Array(payload, signature="y")
            options = dbus.Dictionary({"type": dbus.String(write_type)}, signature="sv")

            def send():
                # No introspection or waiting for I/O inside the lease check.
                writer.WriteValue(data, options, reply_handler=lambda: None, error_handler=errors.append, timeout=4)

            def response():
                if messages:
                    return messages[0]
                if errors:
                    raise BotError("SwitchBot 蓝牙写入失败")
                return None

            if commit is None:
                send()
            else:
                commit(send)
            return wait(response, 7, "等待 SwitchBot 回执超时")

        yield exchange


def basic_info(exchange):
    info = exchange(INFO)
    if len(info) < 11 or info[0] != 1 or info[1] > 100:
        raise BotError("未能读取 SwitchBot 的按压模式")
    if info[9] != 0:
        raise BotError("请先在 SwitchBot App 将这只 Bot 设为按压模式")
    return info


def press_bot(address, commit):
    with connect_bot(address) as exchange:
        info = basic_info(exchange)
        reply = exchange(PRESS, commit)
        if not reply or reply == info:
            raise BotError("未收到本次按压的回执")
        if reply[0] != 1:
            reasons = {3: "设备正忙", 5: "模式不支持", 6: "电量过低", 7: "设备已加密"}
            raise BotRefused("SwitchBot 返回错误：" + reasons.get(reply[0], f"0x{reply[0]:02X}"))


class CleanButton:
    def __init__(self, lock, config=CONFIG, press=press_bot):
        self.lock = lock
        self.press = press
        self.address = configured_address(config)
        self.phase = "idle" if self.address else "unconfigured"
        self.message = "" if self.address else "尚未绑定 SwitchBot"
        self.seq = None
        self.next_press = 0.

    def state(self):
        with self.lock:
            cooldown = max(0, math.ceil(self.next_press - time.monotonic()))
            ready = self.address is not None and self.seq is None and not cooldown
            return {"phase": self.phase, "can_press": ready, "message": self.message,
                    "pending": self.seq is not None, "cooldown_s": cooldown}

    def cancel(self, through=None, reason="操作已取消"):
        # Caller holds the control lock. A write already sent cannot be recalled.
        if self.phase == "connecting" and (through is None or self.seq <= through):
            self.phase, self.message = "cancelled", reason + "，尚未发送按压"

    def request(self, seq, check_lease):
        # Reserve before releasing the control lock so concurrent taps are never queued.
        if not self.address:
            raise Busy(self.message)
        if not self.state()["can_press"]:
            raise Busy("上一次按键操作尚未结束或刚刚完成")
        self.seq = seq
        self.phase, self.message = "connecting", "正在连接 SwitchBot…"
        worker = threading.Thread(target=self._run, args=(check_lease,), name="clean-button", daemon=True)
        try:
            worker.start()
        except RuntimeError as exc:
            self.seq = None
            self.phase, self.message = "failed", "无法启动蓝牙任务"
            raise Busy(self.message) from exc

    def _run(self, check_lease):
        sent = False

        def commit(send):
            nonlocal sent
            with self.lock:
                if self.phase != "connecting" or sent:
                    raise Busy("操作已取消")
                check_lease()
                sent = True
                self.phase, self.message = "sent", "已发送按压，等待 SwitchBot 回执…"
                send()

        try:
            self.press(self.address, commit)
            phase, message = "confirmed", "上次按压已收到 SwitchBot 成功回执"
        except Busy as exc:
            phase, message = "cancelled", f"{exc}，尚未发送按压"
        except BotRefused as exc:
            phase, message = "failed", str(exc)
        except Exception as exc:
            if sent:
                phase, message = "unknown", "按压结果未知，请先查看车身再决定是否重按"
            else:
                phase = "failed"
                message = str(exc) if isinstance(exc, BotError) else "蓝牙连接失败，请检查 SwitchBot 和树莓派蓝牙"
            logging.getLogger("lighting").warning("SwitchBot %s (%s)", phase, type(exc).__name__)
        with self.lock:
            if self.phase != "cancelled":
                self.phase, self.message = phase, message
            if sent:
                self.next_press = time.monotonic() + COOLDOWN
            self.seq = None
