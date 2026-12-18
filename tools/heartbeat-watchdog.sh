#!/bin/bash
# Dead-man's switch for the water heater monitor.
#
# The device emits a syslog heartbeat every 15 minutes. Every other syslog
# message it sends is edge-triggered, so a healthy device is otherwise silent
# and a dead one looks identical to a quiet one. This script detects the
# ABSENCE of heartbeats — the failure the syslog mirror exists to catch.
#
# Deploy on the syslog collector, run from cron every 10 minutes:
#   MAILTO=""
#   ALERT_TO=you@example.com
#   */10 * * * * /usr/local/bin/heartbeat-watchdog.sh
#
# The script sends its own mail with `mail -s` (MAIL_CMD). Don't rely on cron's
# MAILTO: cron writes a header `From: user (Cron Daemon)` with no domain, ssmtp
# passes it through untouched, and a relay that only accepts the authenticated
# mailbox as From (IONOS) rejects every cron mail with 554.
# Without ALERT_TO the alert text is printed to stdout instead (old behaviour).
#
# Alerts are sent once when heartbeats stop, again every REPEAT_MIN while
# they stay stopped, and once more when they come back. The state between
# runs lives in STATE_FILE.
#
# The collector's rsyslog splits remote hosts into /var/log/remote/<host>.log
# with ISO 8601 timestamps. logrotate rotates that file daily (delaycompress,
# so LOGFILE.1 is plain text). Straight after rotation the live file has no
# heartbeat yet, so LOGFILE.1 is searched too.
#
# Exit: 0 healthy, 1 heartbeat stale/missing or the log unreadable,
#       2 an alert was due but could not be sent (retried next run).

set -uo pipefail

LOGFILE="${LOGFILE:-/var/log/remote/waterheater.log}"
MAX_AGE_MIN="${MAX_AGE_MIN:-40}"     # ~2.5 missed 15-min heartbeats
REPEAT_MIN="${REPEAT_MIN:-360}"      # reminder interval during an outage
ALERT_TO="${ALERT_TO:-}"
MAIL_CMD="${MAIL_CMD:-mail}"
LOGGER_CMD="${LOGGER_CMD:-logger}"
STATE_FILE="${STATE_FILE:-/var/tmp/heartbeat-watchdog.state}"
NOW="${WATCHDOG_NOW:-$(date +%s)}"

log() { $LOGGER_CMD -t heartbeat-watchdog -- "$*" 2>/dev/null || true; }

# send SUBJECT BODY -> 0 if delivered (or printed), non-zero otherwise
send() {
    local subject="$1" body="$2"
    if [[ -z "$ALERT_TO" ]]; then
        printf '%s\n%s\n' "$subject" "$body"
        return 0
    fi
    if printf '%s\n' "$body" | $MAIL_CMD -s "$subject" "$ALERT_TO"; then
        log "sent: $subject"
        return 0
    fi
    log "FAILED to send: $subject"
    echo "heartbeat-watchdog: failed to send alert: $subject" >&2
    return 1
}

# --- check ------------------------------------------------------------------
problem=""
if [[ ! -r "$LOGFILE" ]]; then
    problem="cannot read $LOGFILE"
else
    last=$(grep -a '\[heartbeat\] alive' "$LOGFILE" 2>/dev/null | tail -1)
    if [[ -z "$last" && -r "$LOGFILE.1" ]]; then
        last=$(grep -a '\[heartbeat\] alive' "$LOGFILE.1" 2>/dev/null | tail -1)
    fi
    if [[ -z "$last" ]]; then
        problem="no heartbeat found in $LOGFILE or $LOGFILE.1 at all.
Device may be down, or syslog reception has stopped."
    else
        # Field 1 is a full ISO 8601 timestamp with offset, e.g.
        # 2026-08-21T09:25:11-05:00 — self-contained, no year inference.
        ts=$(awk '{print $1}' <<<"$last")
        if ! last_epoch=$(date -d "$ts" +%s 2>/dev/null); then
            problem="could not parse heartbeat timestamp: $ts"
        else
            age_min=$(( (NOW - last_epoch) / 60 ))
            if (( age_min > MAX_AGE_MIN )); then
                problem="no heartbeat for ${age_min} minutes (threshold ${MAX_AGE_MIN}).
Last seen: $last"
            fi
        fi
    fi
fi

# --- state: "ok" or "fail <epoch of last alert sent>" -----------------------
state="ok"; last_sent=0
if [[ -r "$STATE_FILE" ]]; then
    read -r state last_sent <"$STATE_FILE" || true
    [[ "$state" == fail && "$last_sent" =~ ^[0-9]+$ ]] || { state="ok"; last_sent=0; }
fi

save_state() { printf '%s\n' "$1" >"$STATE_FILE" 2>/dev/null || log "cannot write $STATE_FILE"; }

if [[ -n "$problem" ]]; then
    if [[ "$state" == ok ]]; then
        subject="WATER HEATER: heartbeat lost"
    elif (( NOW - last_sent >= REPEAT_MIN * 60 )); then
        subject="WATER HEATER: heartbeat still lost"
    else
        exit 1    # already alerted recently
    fi
    send "$subject" "WATER HEATER: $problem" || exit 2
    save_state "fail $NOW"
    exit 1
fi

if [[ "$state" == fail ]]; then
    send "WATER HEATER: heartbeat back" "WATER HEATER: heartbeats resumed.
Latest: $last" || exit 2
    save_state "ok"
fi
exit 0
