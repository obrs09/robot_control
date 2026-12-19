"""Replay the December disconnects on a virtual UART. No Pi, GPIO or BLE."""
import queue
import threading
import time
from unittest.mock import patch

import test_controls as fixtures
import roomba
import recording


class Port(fixtures.VirtualPort):
    def __init__(self):
        super().__init__()
        self.extra = queue.Queue()
        self.silent = False

    def read(self, n):
        try:
            return self.extra.get_nowait()
        except queue.Empty:
            data = super().read(n)
            return b"" if self.silent else data


class BaseLinkTests(fixtures.IsolatedConsole):
    def test_left_center_flicker_cannot_rearm_between_packets_or_block_escape(self):
        p, b = self.start()
        p.values.update({45:4, 48:124, 27:18})
        fixtures.until(lambda: b.snapshot().get("near")==4)
        s = b.snapshot()
        for field in ("forward_guard","arc_guard","follow_guard"):
            self.assertIn("左中", s[field])
        row = recording.telemetry({"base":s})
        self.assertEqual((row["near_left_center"], row["wall_signal"]), (124,18))
        for _ in range(3):
            p.values[45] = 0
            fixtures.until(lambda: b.snapshot().get("near")==0)
            time.sleep(.04)
            self.assertTrue(b.snapshot()["arc_guard"])
            with self.assertRaises(ValueError): b.drive("forward",60)
            with self.assertRaises(ValueError): b.drive_arc(50,60,b.odom_epoch)
            with self.assertRaises(ValueError): b.drive_follow(50,50,b.odom_epoch,time.monotonic()+1)
            p.values[45] = 4
            fixtures.until(lambda: b.snapshot().get("near")==4)
        b.drive("back",35)
        fixtures.until(lambda: p.wheels==(-35,-35))
        b.drive(None,0)
        p.values[45] = 0
        fixtures.until(lambda: not b.snapshot()["forward_guard"] and not b.zero_pending)
        self.assertEqual(p.wheels,(0,0))
        b.drive("forward",35)
        fixtures.until(lambda: p.wheels==(35,35))
        p.values[45] = 4
        fixtures.until(lambda: p.wheels==(0,0), .2)
        p.values[45] = 0
        fixtures.until(lambda: not b.snapshot()["forward_guard"] and not b.zero_pending)
        self.assertEqual(p.wheels,(0,0))
        with self.assertRaises(ValueError): b.drive("forward",35)

    def test_side_ir_does_not_latch_manual_forward_or_mask_bump_and_drop(self):
        p,b = self.start()
        p.values[45] = 1
        fixtures.until(lambda: b.snapshot().get("near")==1)
        self.assertFalse(b.snapshot()["forward_guard"])
        self.assertTrue(b.snapshot()["follow_guard"])
        p.values[7] = 2
        fixtures.until(lambda: b.snapshot().get("bump")==2)
        self.assertIn("碰撞",b.snapshot()["arc_guard"])
        p.values[7] = 14
        fixtures.until(lambda: b.snapshot().get("bump")==14)
        with self.assertRaisesRegex(ValueError,"悬空"): b.drive("back",35)

    def start(self):
        p = Port()
        b = self.virtual_base(lambda *a, **kw: p)
        fixtures.until(lambda: b.snapshot()["online"])
        return p, b

    def test_split_boot_drops_drive_once_and_preserves_zero_handshake(self):
        p,b = self.start()
        epoch = b.odom_epoch
        b.drive("forward", 60)
        fixtures.until(lambda: p.wheels == (60,60))
        p.silent = True
        for chunk in (b"junkSoft re", b"set!\r\n", b"iRob", b"otBoot V2"):
            p.extra.put(chunk)
        fixtures.until(lambda: b.snapshot().get("reset_count")==1, .35)
        fixtures.until(lambda: p.wheels == (0,0))
        snap = b.snapshot()
        self.assertFalse(snap["online"])
        self.assertTrue(snap["zero_pending"])
        self.assertEqual(snap["link_state"], "rebooting")
        self.assertEqual(snap["reset_marker"],"soft_reset")
        self.assertGreaterEqual(snap["discarded_bytes"],11)
        self.assertEqual(b.odom_epoch, epoch+1)
        self.assertEqual(snap["stream_losses"], 1)
        with self.assertRaises(ValueError): b.drive("forward", 60)
        p.extra.put(fixtures.frame({22:15000,35:2,41:35}))
        time.sleep(.04)
        self.assertTrue(b.zero_pending)
        p.silent = False
        fixtures.until(lambda: b.snapshot()["online"] and not b.zero_pending)
        self.assertIsNone(b.direction)
        self.assertEqual(p.wheels, (0,0))
        self.assertEqual(b.snapshot()["reset_count"], 1)
        self.assertEqual(b.odom_epoch, epoch+1)
        with self.assertRaises(ValueError):
            b.drive("forward",60,b.odom_epoch)
        b.drive(None,0)  # Release the old hold before authorizing a fresh press.
        for stale in (epoch, None):
            with self.assertRaises(ValueError):
                b.drive("forward",60,stale)
        self.assertEqual(p.wheels,(0,0))
        b.drive("forward",60,b.odom_epoch)
        fixtures.until(lambda: p.wheels==(60,60))
        b.drive(None,0)
        row = recording.telemetry({"base": b.snapshot()})
        self.assertEqual(row["base_reset_count"], 1)
        self.assertEqual(row["base_link_state"], "online")

    def test_boot_without_reset_defers_normal_retries_and_never_offers_wake(self):
        p,b = self.start()
        p.silent = True
        p.extra.put(b"iRobotBoot V2")
        fixtures.until(lambda: b.snapshot().get("link_state")=="rebooting", .35)
        b.view_until = time.monotonic()+10
        with patch.object(roomba, "REOPEN_AFTER", .01):
            time.sleep(.55)
        self.assertEqual(b.reopens, 0)
        self.assertEqual(b.stream_retries, 1)
        self.assertEqual(b.snapshot()["reset_marker"],"boot_banner")
        self.assertFalse(b.snapshot()["wake_allowed"])
        with self.assertRaises(ValueError): b.authorize_button(True)

    def test_idle_silence_requires_history_and_no_new_bytes(self):
        p,b = self.start()
        p.silent = True
        fixtures.until(lambda: not b.snapshot()["online"])
        self.assertFalse(b.snapshot()["wake_allowed"])
        with b.lock:
            b.port_since -= 65
            b.last_valid -= 65
            b.last_rx -= 65
            self.assertEqual(b.snapshot()["link_state"], "silent")
            b.idle_since = b.last_valid-299
            self.assertEqual(b.snapshot()["link_state"], "sleep_suspected")
            self.assertTrue(b.snapshot()["wake_allowed"])
            b.packet[34] = 2
            self.assertFalse(b.snapshot()["wake_allowed"])
            b.packet[34] = 0
            b.last_rx = time.monotonic()
            self.assertFalse(b.snapshot()["wake_allowed"])
            self.assertEqual(b.snapshot()["link_state"], "non_telemetry")

    def test_wake_lease_rechecked_if_vehicle_recovers_during_ble(self):
        p,b = self.start()
        app = self.console(Roomba=b)
        app.clean_button.address = "test"
        lease = app.claim("pc")
        self.assertEqual(self.command(app,lease,1,"wake_base")[0],409)
        p.silent = True
        fixtures.until(lambda: not b.snapshot()["online"])
        with b.lock:
            b.port_since -= 65
            b.last_valid -= 65
            b.last_rx -= 65
            b.idle_since = b.last_valid-299
        writes = []
        entered, go = threading.Event(), threading.Event()
        def press(address, commit):
            entered.set()
            go.wait(1.5)
            commit(lambda: writes.append(address))
        app.clean_button.press = press
        self.addCleanup(go.set)
        self.assertEqual(self.command(app,lease,2,"wake_base")[0],200)
        self.assertTrue(entered.wait(1))
        p.silent = False
        fixtures.until(lambda: b.snapshot()["online"])
        go.set()
        fixtures.until(lambda: app.clean_button.seq is None)
        self.assertEqual(app.clean_button.phase, "cancelled")
        self.assertFalse(writes)

    def test_explicit_wake_once_and_observe_then_reset(self):
        p,b = self.start()
        app = self.console(Roomba=b)
        writes = []
        app.clean_button.address = "test"
        app.clean_button.press = lambda address,commit: commit(lambda: writes.append(address))
        lease = app.claim("pc")
        p.silent = True
        fixtures.until(lambda: not b.snapshot()["online"])
        with b.lock:
            b.port_since -= 65
            b.last_rx -= 65
            b.last_valid -= 65
            b.idle_since = b.last_valid-299
        self.assertEqual(self.command(app,lease,1,"wake_base")[0],200)
        fixtures.until(lambda: app.clean_button.seq is None)
        self.assertEqual(writes, ["test"])
        self.assertFalse(b.snapshot()["wake_allowed"])
        self.assertEqual(b.snapshot()["link_state"], "waking")
        p.silent = False
        fixtures.until(lambda: b.snapshot()["online"])
        self.assertEqual(b.snapshot()["link_state"], "observing")
        self.assertEqual(self.command(app,lease,2,"wake_base")[0],409)
        self.assertEqual(writes, ["test"])

    def test_markers_must_not_bridge_a_valid_telemetry_frame(self):
        p,b = self.start()
        p.extra.put(b"Soft re"+fixtures.frame(p.values)+b"set!")
        time.sleep(.1)
        self.assertEqual(b.snapshot()["reset_count"],0)
        self.assertTrue(b.snapshot()["online"])

    def test_cold_silence_is_not_a_sleep_diagnosis_and_disconnect_blocks_button(self):
        p = Port()
        p.silent = True
        b = self.virtual_base(lambda *a, **kw:p)
        fixtures.until(lambda: b.port_since is not None)
        with b.lock:
            self.assertFalse(b.snapshot()["wake_allowed"])
            # Advance the snapshot clock even on a freshly booted test VM.
            with patch.object(roomba,"time") as clock:
                clock.monotonic.return_value = b.port_since+61
                self.assertEqual(b.snapshot()["link_state"], "silent")
                self.assertTrue(b.snapshot()["wake_allowed"])
            b.port_since = None
            self.assertEqual(b.snapshot()["link_state"], "port_down")
            with self.assertRaises(ValueError): b.authorize_button(True)

    def test_partial_recovery_needs_continuous_zero_frames(self):
        p,b = self.start()
        p.silent = True
        p.extra.put(b"Soft reset!")
        fixtures.until(lambda:b.snapshot()["reset_count"]==1)
        for speed in (0,45,0,25,0):
            p.extra.put(fixtures.frame({22:15000,35:2,41:speed}))
            time.sleep(.055)
            self.assertFalse(b.snapshot()["online"])
        self.assertEqual(b.snapshot()["stream_losses"],1)
        p.silent = False
        fixtures.until(lambda:b.snapshot()["online"])
