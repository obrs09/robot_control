import json
import tempfile
import threading
import time
import unittest
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import Mock, patch

import test_controls as fixtures  # Install the workstation GPIO stub before importing control.
import clean_button as bot
import control


ADDRESS = "00:11:22:33:3B:D5"
NORMAL = bytes.fromhex("01643164000000A10000024800")


class ProtocolTests(unittest.TestCase):
    def test_only_complete_mac_is_accepted(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bot.json"
            self.assertIsNone(bot.configured_address(path))
            for value in ("3B:D5", "invalid", None, []):
                path.write_text(json.dumps({"address": value}))
                self.assertIsNone(bot.configured_address(path))
            path.write_text(json.dumps({"address": ADDRESS.lower()}))
            self.assertEqual(bot.configured_address(path), ADDRESS)

    def test_selected_bot_cannot_borrow_other_bots_characteristics(self):
        def objects(name):
            svc = name + "/service"
            return {svc: {bot.SERVICE: {"Device": name, "UUID": bot.BOT_SERVICE}},
                    svc + "/write": {bot.CHAR: {"Service": svc, "UUID": bot.WRITE, "Flags": ["write"]}},
                    svc + "/notify": {bot.CHAR: {"Service": svc, "UUID": bot.NOTIFY, "Flags": ["notify"]}}}
        both = {**objects("other"), **objects("selected")}
        self.assertEqual(bot.characteristics(both, "selected"),
                         ("selected/service/write", "selected/service/notify", "request"))
        del both["selected/service/notify"]
        with self.assertRaises(bot.BotError):
            bot.characteristics(both, "selected")

    def exchange(self, info=NORMAL, ack=b"\x01\xff\x00"):
        writes = []

        @contextmanager
        def connect(address):
            self.assertEqual(address, ADDRESS)

            def exchange(payload, commit=None):
                if commit is None:
                    writes.append(payload)
                    return info
                commit(lambda: writes.append(payload))
                if isinstance(ack, Exception):
                    raise ack
                return ack
            yield exchange

        patched = patch.object(bot, "connect_bot", connect)
        patched.start()
        self.addCleanup(patched.stop)
        return writes

    def test_single_press_after_basic_info_and_no_repeat_on_error(self):
        for ack, error in [(b"\x01\xff\x00", None), (b"\x03", bot.BotRefused),
                           (NORMAL, bot.BotError), (TimeoutError(), TimeoutError)]:
            with self.subTest(ack=ack):
                writes = self.exchange(ack=ack)
                if error:
                    with self.assertRaises(error):
                        bot.press_bot(ADDRESS, lambda send: send())
                else:
                    bot.press_bot(ADDRESS, lambda send: send())
                self.assertEqual(writes, [b"\x57\x02", b"\x57\x01\x00"])

    def test_different_mode_or_invalid_info_never_reaches_press(self):
        for info in (NORMAL[:9] + b"\x10" + NORMAL[10:], NORMAL[:3], b"\x07"):
            writes = self.exchange(info=info)
            gate = Mock()
            with self.assertRaises(bot.BotError):
                bot.press_bot(ADDRESS, gate)
            gate.assert_not_called()
            self.assertEqual(writes, [bot.INFO])


class ConsoleButtonTests(fixtures.IsolatedConsole):
    def button_console(self, press, configured=True):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        path = Path(directory.name) / "bot.json"
        if configured:
            path.write_text(json.dumps({"address": ADDRESS}))
        with patch.object(control, "CleanButton", lambda lock: bot.CleanButton(lock, path, press)):
            return self.console()

    def settled(self, app):
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            with app.lock:
                if app.clean_button.seq is None:
                    return app.clean_button.state()
            time.sleep(.005)
        self.fail("button worker did not finish")

    def test_absent_configuration_only_disables_button(self):
        press = Mock()
        app = self.button_console(press, configured=False)
        token = app.claim("pc")
        self.assertFalse(app.snapshot("pc")["clean_button"]["can_press"])
        self.assertEqual(self.command(app, token, 1, "press_clean")[0], 409)
        self.assertEqual(self.command(app, token, 2, "drive_stop")[0], 200)
        press.assert_not_called()

    def test_only_fresh_explicit_owner_request_sends_and_duplicate_is_rejected(self):
        writes, entered, proceed = [], threading.Event(), threading.Event()

        def press(address, commit):
            entered.set()
            proceed.wait(2)
            commit(lambda: writes.append(address))

        app = self.button_console(press)
        self.addCleanup(proceed.set)
        lease = app.claim("pc")
        packet = dict(action="press_clean", lease=lease, seq=2, stamp=time.monotonic())
        self.assertEqual(self.post(app, "command", packet, identity="phone")[0], 409)
        self.assertEqual(self.post(app, "command", dict(packet, stamp=0))[0], 409)
        self.assertFalse(entered.is_set())
        self.assertEqual(self.post(app, "command", packet)[0], 200)
        self.assertTrue(entered.wait(1))
        self.assertEqual(self.post(app, "command", packet)[0], 409)
        self.assertEqual(self.command(app, lease, 3, "press_clean")[0], 409)
        self.assertEqual(self.command(app, lease, 1, "drive_stop")[0], 200)
        self.assertEqual(app.snapshot("pc")["clean_button"]["phase"], "connecting")
        self.assertEqual(self.post(app, "heartbeat", {"lease": lease})[0], 200)
        proceed.set()
        result = self.settled(app)
        self.assertEqual(result["phase"], "confirmed")
        self.assertFalse(result["can_press"])
        self.assertFalse(result["pending"])
        self.assertGreater(result["cooldown_s"], 0)
        self.assertEqual(self.command(app, lease, 4, "press_clean")[0], 409)
        self.assertEqual(writes, [ADDRESS])

    def test_release_handoff_stop_base_stop_and_expiry_cancel_before_write(self):
        for event in ("release", "stop", "drive_stop", "expire"):
            with self.subTest(event=event):
                writes, entered, proceed = [], threading.Event(), threading.Event()

                def press(address, commit):
                    entered.set()
                    proceed.wait(2)
                    commit(lambda: writes.append(address))

                app = self.button_console(press)
                self.addCleanup(proceed.set)
                lease = app.claim("pc")
                self.assertEqual(self.command(app, lease, 1, "press_clean")[0], 200)
                self.assertTrue(entered.wait(1))
                if event == "expire":
                    # The guard must enforce the deadline even before the watchdog runs.
                    with app.lock:
                        app.last_seen -= control.LEASE_SECONDS + .1
                        proceed.set()
                elif event == "drive_stop":
                    self.assertEqual(self.command(app, lease, 2, "drive_stop")[0], 200)
                else:
                    self.assertEqual(self.post(app, event, {"lease": lease})[0], 200)
                    app.claim("phone")
                proceed.set()
                state = self.settled(app)
                self.assertEqual(state["phase"], "cancelled")
                self.assertIn({"drive_stop":"停车请求","expire":"控制连接超时"}.get(event,"释放控制"),
                              state["message"])
                self.assertTrue(state["can_press"])
                self.assertEqual(writes, [])

    def test_lost_ack_after_stop_is_unknown_and_never_replayed(self):
        sent, proceed = threading.Event(), threading.Event()
        writes = []

        def press(address, commit):
            commit(lambda: writes.append(address))
            sent.set()
            proceed.wait(2)
            raise TimeoutError()

        app = self.button_console(press)
        self.addCleanup(proceed.set)
        lease = app.claim("pc")
        self.assertEqual(self.command(app, lease, 1, "press_clean")[0], 200)
        self.assertTrue(sent.wait(1))
        self.assertEqual(self.post(app, "stop", {})[0], 200)
        other = app.claim("phone")
        self.assertEqual(app.snapshot("phone")["clean_button"]["phase"], "sent")
        proceed.set()
        self.assertEqual(self.settled(app)["phase"], "unknown")
        packet = dict(action="press_clean", lease=other, seq=1, stamp=time.monotonic())
        self.assertEqual(self.post(app, "command", packet, identity="phone")[0], 409)
        self.assertEqual(writes, [ADDRESS])

    def test_unreachable_accessory_leaves_lease_and_drive_controls_usable(self):
        press = Mock(side_effect=bot.BotError("找不到已绑定的 SwitchBot"))
        app = self.button_console(press)
        lease = app.claim("pc")
        self.assertEqual(self.command(app, lease, 1, "press_clean")[0], 200)
        self.assertEqual(self.settled(app)["phase"], "failed")
        self.assertEqual(app.snapshot("pc")["control"], "yours")
        self.assertEqual(self.command(app, lease, 2, "drive_stop")[0], 200)
        press.assert_called_once()
