"""End-to-end tests for tools/heartbeat-watchdog.sh.

The real script runs in a subprocess, with a fake `mail` (records its
arguments and body) and a fixed clock (WATCHDOG_NOW). No mail is sent and
nothing is written to the system log.
"""
import os
import shutil
import subprocess
from datetime import datetime, timedelta, timezone

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPT = os.path.join(ROOT, "tools", "heartbeat-watchdog.sh")
TZ = timezone(timedelta(hours=-6))
NOW = datetime(2026, 12, 18, 12, 0, 0, tzinfo=TZ)

pytestmark = pytest.mark.skipif(shutil.which("bash") is None, reason="needs bash")


def hb(when):
    return f"{when.isoformat()} waterheater waterheater: [heartbeat] alive flash_code=1\n"


def other(when):
    return f"{when.isoformat()} waterheater waterheater: [wifi] WiFi reconnected\n"


class Env:
    def __init__(self, tmp_path):
        self.tmp = tmp_path
        self.log = tmp_path / "waterheater.log"
        self.log1 = tmp_path / "waterheater.log.1"
        self.state = tmp_path / "state"
        self.sent = tmp_path / "sent"
        self.mail = tmp_path / "fake-mail"
        self.set_mail_ok(True)

    def set_mail_ok(self, ok):
        self.mail.write_text(
            "#!/bin/bash\n"
            f'{{ echo "ARGS: $*"; cat; echo "--END--"; }} >> "{self.sent}"\n'
            f"exit {0 if ok else 1}\n"
        )
        self.mail.chmod(0o755)

    def run(self, now=NOW, alert_to="alerts@example.com", **extra):
        env = {
            "PATH": os.environ["PATH"],
            "LOGFILE": str(self.log),
            "STATE_FILE": str(self.state),
            "MAIL_CMD": str(self.mail),
            "LOGGER_CMD": "true",
            "ALERT_TO": alert_to,
            "WATCHDOG_NOW": str(int(now.timestamp())),
            **extra,
        }
        return subprocess.run(["bash", SCRIPT], env=env, capture_output=True, text=True)

    def mails(self):
        if not self.sent.exists():
            return []
        return [m for m in self.sent.read_text().split("--END--\n") if m.strip()]


@pytest.fixture
def e(tmp_path):
    return Env(tmp_path)


def test_healthy_is_silent(e):
    e.log.write_text(hb(NOW - timedelta(minutes=10)))
    r = e.run()
    assert r.returncode == 0 and r.stdout == "" and e.mails() == []


def test_stale_heartbeat_mails_alert_with_subject_and_recipient(e):
    e.log.write_text(hb(NOW - timedelta(minutes=90)) + other(NOW - timedelta(minutes=5)))
    r = e.run()
    assert r.returncode == 1
    (m,) = e.mails()
    assert "ARGS: -s WATER HEATER: heartbeat lost alerts@example.com" in m
    assert "no heartbeat for 90 minutes (threshold 40)" in m
    assert r.stdout == ""  # nothing for cron to mail


def test_just_after_rotation_uses_previous_file(e):
    # Bug 2026-12-18: live file freshly rotated, no heartbeat in it yet.
    e.log.write_text(other(NOW - timedelta(minutes=2)))
    e.log1.write_text(hb(NOW - timedelta(minutes=12)))
    r = e.run()
    assert r.returncode == 0 and e.mails() == []


def test_rotated_file_heartbeat_still_counts_as_stale_if_old(e):
    e.log.write_text("")
    e.log1.write_text(hb(NOW - timedelta(minutes=70)))
    assert e.run().returncode == 1
    assert "no heartbeat for 70 minutes" in e.mails()[0]


def test_live_file_wins_over_rotated(e):
    e.log.write_text(hb(NOW - timedelta(minutes=5)))
    e.log1.write_text(hb(NOW - timedelta(hours=20)))
    assert e.run().returncode == 0


def test_no_heartbeat_anywhere(e):
    e.log.write_text(other(NOW))
    assert e.run().returncode == 1
    assert "no heartbeat found in" in e.mails()[0]


def test_unreadable_log_alerts(e):
    r = e.run()  # log file never created
    assert r.returncode == 1
    assert "cannot read" in e.mails()[0]


def test_one_alert_per_outage_then_reminder_then_recovery(e):
    last = NOW - timedelta(minutes=60)
    e.log.write_text(hb(last))
    assert e.run().returncode == 1
    for minutes in (10, 20, 350):  # within REPEAT_MIN: silent
        assert e.run(now=NOW + timedelta(minutes=minutes)).returncode == 1
    assert len(e.mails()) == 1
    e.run(now=NOW + timedelta(minutes=360))
    assert len(e.mails()) == 2 and "heartbeat still lost" in e.mails()[1]
    # heartbeat comes back
    back = NOW + timedelta(minutes=365)
    e.log.write_text(hb(last) + hb(back))
    assert e.run(now=back + timedelta(minutes=1)).returncode == 0
    assert len(e.mails()) == 3 and "heartbeat back" in e.mails()[2]
    # healthy afterwards: nothing more
    assert e.run(now=back + timedelta(minutes=11)).returncode == 0
    assert len(e.mails()) == 3


def test_mail_failure_is_retried_next_run(e):
    e.log.write_text(hb(NOW - timedelta(minutes=60)))
    e.set_mail_ok(False)
    r = e.run()
    assert r.returncode == 2 and "failed to send" in r.stderr
    assert not e.state.exists() or e.state.read_text().startswith("ok")
    e.set_mail_ok(True)
    assert e.run(now=NOW + timedelta(minutes=10)).returncode == 1
    assert "heartbeat lost" in e.mails()[-1]  # first alert, not a reminder


def test_without_alert_to_prints_like_before(e):
    e.log.write_text(hb(NOW - timedelta(minutes=60)))
    r = e.run(alert_to="")
    assert r.returncode == 1 and "heartbeat lost" in r.stdout and e.mails() == []


def test_corrupt_state_file_treated_as_ok(e):
    e.state.write_text("garbage\n")
    e.log.write_text(hb(NOW - timedelta(minutes=60)))
    assert e.run().returncode == 1
    assert "heartbeat lost" in e.mails()[0]
