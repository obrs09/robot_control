"""Drive the real policy and service decisions against private files and a fake nmcli."""
import importlib.util
import os
import shlex
import subprocess
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import selector_service as service

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("selector_update", HERE/"update-selector.py")
update = importlib.util.module_from_spec(spec)
spec.loader.exec_module(update)
HOME_A, HOME_B, AP = (f"00000000-0000-4000-8000-{n:012d}" for n in (1, 2, 3))


class WifiTests(unittest.TestCase):
    def setUp(self):
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.root = Path(work.name)
        self.config, self.policy, self.ack = (self.root/name for name in ("config", "selector", "accepted"))
        self.policy.write_bytes((HERE/"lighting-wifi").read_bytes())
        self.edit(HOME_A)
        self.active = self.root/"active"
        self.attempts = self.root/"attempts"
        fake = self.root/"nmcli"
        fake.write_text(f"""#!/bin/sh
set -eu
cd {shlex.quote(str(self.root))}
case "$*" in
  *GENERAL.STATE*) if [ -s active ]; then echo 100; else echo 30; fi ;;
  *--active*) if [ -s active ]; then echo "$(cat active):wlan0"; fi ;;
  *"connection up uuid"*) echo "$6" >> attempts
    if [ "$6" = "{HOME_A}" ]; then
      if [ -f replacement ]; then mv replacement config; echo "{HOME_B}" > active; fi
      exit 1
    fi
    echo "$6" > active ;;
  *) exit 9 ;;
esac
""")
        fake.chmod(0o755)
        self.now = 100.
        for key, val in (("CONFIG", self.config), ("POLICY", self.policy), ("ACK", self.ack), ("NMCLI", str(fake))):
            self.patch(service, key, val)
        self.patch(service.time, "monotonic", lambda: self.now)
        self.worker = service.Selector(SimpleNamespace(pw_uid=1234, pw_gid=1234))
        # Unit tests need no system account. Exercise the same policy as the current user.
        def decide(state, elapsed):
            args = ["/bin/sh", str(self.policy), state, str(int(elapsed)), "failed" if self.worker.failed_home else "pending"]
            return subprocess.run(args, check=False).returncode
        self.patch(self.worker, "decide", decide)

    def patch(self, obj, key, val):
        override = patch.object(obj, key, val)
        override.start()
        self.addCleanup(override.stop)

    def edit(self, home, name="config"):
        tmp = self.root/"next"
        tmp.write_text(f"HOME_UUID={home}\nFIELD_UUID={AP}\n")
        tmp.replace(self.root/name)

    def test_change_connected_home_without_activating_a_profile(self):
        self.active.write_text(HOME_A)
        self.worker.step()
        self.edit(HOME_B)
        self.active.write_text(HOME_B)
        self.now += 40
        self.worker.step()
        self.assertFalse(self.attempts.exists())

    def test_fallback_when_home_unavailable(self):
        self.worker.step()
        self.now += 24
        self.worker.step()
        self.assertFalse(self.attempts.exists())
        self.now += 1
        self.worker.step()
        self.worker.step()
        self.assertEqual(self.attempts.read_text().splitlines(), [HOME_A, AP])
        self.assertEqual(self.active.read_text().strip(), AP)

    def test_old_failed_association_cannot_switch_new_home_to_hotspot(self):
        self.worker.step()
        self.edit(HOME_B, "replacement")
        self.now += 26
        self.worker.step()
        self.worker.step()
        self.assertEqual(self.active.read_text().strip(), HOME_B)
        self.assertEqual(self.attempts.read_text().splitlines(), [HOME_A])

    def test_policy_cannot_replace_an_active_home_or_hotspot(self):
        for current, decision in ((HOME_A, service.FIELD), (AP, service.HOME)):
            self.active.write_text(current)
            with patch.object(self.worker, "decide", return_value=decision):
                self.worker.step()
        self.assertFalse(self.attempts.exists())

    def test_field_requires_a_failed_home_attempt_and_a_known_decision(self):
        self.policy.write_text("exit 11\n")
        self.worker.step()
        self.assertFalse(self.attempts.exists())
        accepted = self.ack.read_text()
        self.policy.write_text("exit 99\n")
        with self.assertRaises(ValueError):
            self.worker.step()
        self.assertEqual(self.ack.read_text(), accepted)
        self.assertFalse(self.attempts.exists())

    def test_policy_process_drops_uid_gid_and_supplementary_groups(self):
        with patch.object(service.subprocess, "run", return_value=SimpleNamespace(returncode=0)) as child:
            service.Selector.decide(self.worker, "home", 0)
        args = child.call_args.kwargs
        self.assertEqual((args["user"],args["group"],args["extra_groups"]), (1234,1234,()))
        self.assertEqual(child.call_args.args[0][:2], ["/bin/sh",str(self.policy)])
        with self.assertRaises(ValueError):
            service.Selector(SimpleNamespace(pw_uid=0, pw_gid=1234))

    def test_ordinary_update_waits_for_acceptance_and_restores_a_failed_release(self):
        self.active.write_text(HOME_A)
        self.patch(update, "POLICY", self.policy)
        self.patch(update, "ACK", self.ack)
        def accepted(revision):
            try: self.worker.step()
            except ValueError: return False
            return self.ack.read_text() == revision
        self.patch(update, "accepted", accepted)
        self.patch(os, "geteuid", lambda: 1234)
        new = b"# next policy\nexit 0\n"
        self.assertEqual(update.publish(new), self.ack.read_text())
        with self.assertRaisesRegex(RuntimeError, "did not accept"):
            update.publish(b"exit 99\n")
        self.assertEqual(self.policy.read_bytes(), new)
        self.assertEqual(update.version(self.policy), self.ack.read_text())
        # Simulate an interrupted publisher that already replaced the live file.
        update.replace(self.policy, b"exit 88\n")
        with self.assertRaisesRegex(RuntimeError, "did not accept"):
            update.publish(b"exit 77\n")
        self.assertEqual(self.policy.read_bytes(), new)
        self.assertEqual(update.version(self.policy), self.ack.read_text())
        self.assertFalse(self.attempts.exists())


if __name__ == "__main__": unittest.main()
