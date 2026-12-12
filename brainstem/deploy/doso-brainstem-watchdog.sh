#!/usr/bin/env bash
set -euo pipefail

# Crash-loop / boot-count auto-rollback watchdog for DOSO Brainstem atomic releases.
# Invoked either by systemd OnFailure=doso-brainstem-watchdog.service (immediate rollback
# after StartLimitBurst exhaustion) or periodically via doso-brainstem-watchdog.timer.
#
# Physical Motion Safety Contract:
#   NEVER interrupts or rolls back a running Brainstem while motors are energized
#   (`motor_output_enabled == true`) or the robot is not grounded/damped.
#
# OTA Mutex Contract:
#   Yields cleanly while `doso-ota` holds `$DOSO_OTA_LOCK_FILE` (default
#   `/var/lib/doso-ota/ota-in-progress`) with age < `$DOSO_OTA_LOCK_STALE_SEC` (default 900s).

BRAINSTEM_ROOT="${DOSO_BRAINSTEM_ROOT:-/opt/doso/components/brainstem}"
CURRENT_LINK="${DOSO_BRAINSTEM_CURRENT_LINK:-$BRAINSTEM_ROOT/current}"
LKG_LINK="${DOSO_BRAINSTEM_LKG_LINK:-$BRAINSTEM_ROOT/last-known-good}"
PREV_LINK="${DOSO_BRAINSTEM_PREV_LINK:-$BRAINSTEM_ROOT/previous-good}"
RELEASES_DIR="${DOSO_BRAINSTEM_RELEASES_DIR:-$BRAINSTEM_ROOT/releases}"
HEALTH_URL="${DOSO_BRAINSTEM_HEALTH_URL:-http://127.0.0.1:5054/health}"
UNIT_NAME="${DOSO_BRAINSTEM_UNIT:-doso-brainstem.service}"
STATE_FILE="${DOSO_BRAINSTEM_WATCHDOG_STATE:-/run/doso-brainstem-watchdog.state}"
OTA_LOCK_FILE="${DOSO_OTA_LOCK_FILE:-/var/lib/doso-ota/ota-in-progress}"
OTA_LOCK_STALE_SEC="${DOSO_OTA_LOCK_STALE_SEC:-900}"
MAX_FAILS="${DOSO_BRAINSTEM_WATCHDOG_MAX_FAILS:-3}"
WINDOW_SEC="${DOSO_BRAINSTEM_WATCHDOG_WINDOW_SEC:-180}"
COOLDOWN_SEC="${DOSO_BRAINSTEM_WATCHDOG_COOLDOWN_SEC:-300}"
ON_FAILURE="${DOSO_BRAINSTEM_WATCHDOG_ON_FAILURE:-0}"
SKIP_SYSTEMCTL="${DOSO_BRAINSTEM_WATCHDOG_SKIP_SYSTEMCTL:-0}"
REQUIRE_SAFE="${DOSO_BRAINSTEM_WATCHDOG_REQUIRE_SAFE:-1}"

log_msg() {
    local msg="$1"
    if command -v logger >/dev/null 2>&1; then
        logger -t doso-brainstem-watchdog "$msg" || true
    fi
    printf '[doso-brainstem-watchdog] %s\n' "$msg" >&2
}

write_state_atomic() {
    local target="$1" first_ts="$2" count="$3" last_rb="$4"
    local parent
    parent="$(dirname "$STATE_FILE")"
    mkdir -p "$parent"
    local tmp="${STATE_FILE}.tmp.$$"
    printf '%s %s %s %s\n' "$target" "$first_ts" "$count" "$last_rb" > "$tmp"
    mv -f "$tmp" "$STATE_FILE"
}

check_ota_lock() {
    if [ ! -f "$OTA_LOCK_FILE" ]; then
        return 0
    fi
    local status="stale" age="-1" job_id="unknown" comp="unknown" phase="unknown"
    local mtime_s parsed=""
    mtime_s="$(stat -c %Y "$OTA_LOCK_FILE" 2>/dev/null || echo 0)"
    if command -v python3 >/dev/null 2>&1; then
        parsed="$(python3 -c '
import json, sys, time

try:
    stale_sec = max(1, int(sys.argv[1]))
except Exception:
    stale_sec = 900
try:
    mtime_s = float(sys.argv[2])
except Exception:
    mtime_s = 0.0

now = time.time()
max_future_skew = 60.0
job_id = "unknown"
comp = "unknown"
phase = "unknown"
age = None

try:
    data = json.loads(sys.stdin.read())
    if isinstance(data, dict):
        job_id = str(data.get("jobId") or "unknown")
        comp = str(data.get("component") or "unknown")
        phase = str(data.get("phase") or "unknown")
        started_ms = data.get("startedAtMs")
        if isinstance(started_ms, (int, float)) and not isinstance(started_ms, bool) and started_ms > 0:
            cand_age = now - (float(started_ms) / 1000.0)
            if cand_age >= -max_future_skew:
                age = max(0, int(cand_age))
except Exception:
    pass

if age is None and mtime_s > 0:
    mtime_age = now - mtime_s
    if mtime_age >= -max_future_skew:
        age = max(0, int(mtime_age))

def clean(val):
    out = "".join(c if (c.isalnum() or c in "-_.:") else "_" for c in val)
    return out or "unknown"

if age is None:
    print(f"stale -1 {clean(job_id)} {clean(comp)} {clean(phase)}")
elif age < stale_sec:
    print(f"active {age} {clean(job_id)} {clean(comp)} {clean(phase)}")
else:
    print(f"stale {age} {clean(job_id)} {clean(comp)} {clean(phase)}")
' "$OTA_LOCK_STALE_SEC" "$mtime_s" < "$OTA_LOCK_FILE" 2>/dev/null || true)"
    fi
    if [ -n "$parsed" ]; then
        read -r status age job_id comp phase <<< "$parsed"
    elif [ "$mtime_s" -gt 0 ]; then
        local now_s diff_s
        now_s="$(date +%s)"
        diff_s=$((now_s - mtime_s))
        if [ "$diff_s" -ge -60 ] && [ "$diff_s" -lt "$OTA_LOCK_STALE_SEC" ]; then
            status="active"
            age=$((diff_s < 0 ? 0 : diff_s))
        else
            status="stale"
            age="$diff_s"
        fi
    fi

    if [ "$status" = "active" ]; then
        log_msg "Yielding during active OTA (lock=$OTA_LOCK_FILE jobId=$job_id component=$comp phase=$phase age=${age}s ttl=${OTA_LOCK_STALE_SEC}s)"
        exit 0
    fi
    log_msg "Ignoring stale OTA lockfile $OTA_LOCK_FILE (jobId=$job_id component=$comp phase=$phase age=${age}s >= ttl=${OTA_LOCK_STALE_SEC}s)"
}

# 0. Yield cleanly whenever doso-ota is actively installing/verifying/rolling back.
check_ota_lock

cur_target="$(readlink -f "$CURRENT_LINK" 2>/dev/null || true)"
if [ -z "$cur_target" ]; then
    log_msg "Current symlink $CURRENT_LINK is unset; skipping"
    exit 0
fi

# 1. Probe live Brainstem /health (bypassing any HTTP proxy for loopback).
health_json=""
if health_json="$(curl -fsS --noproxy '*' -m 2 "$HEALTH_URL" 2>/dev/null || true)" && [ -n "$health_json" ]; then
    # Parse ok, brainstem_ready, motor_output_enabled, cms_state safely.
    parsed="$(python3 -c '
import json, sys
try:
    d = json.loads(sys.stdin.read())
except Exception:
    print("parse_err")
    raise SystemExit(0)
ok = bool(d.get("ok"))
ready = bool(d.get("brainstem_ready"))
motors = bool(d.get("motor_output_enabled"))
cms = str(d.get("cms_state") or "").strip().lower()
print(f"{int(ok)} {int(ready)} {int(motors)} {cms}")
' <<< "$health_json" 2>/dev/null || echo "parse_err")"

    if [ "$parsed" != "parse_err" ]; then
        read -r h_ok h_ready h_motors h_cms <<< "$parsed"
        if [ "$h_ok" = "1" ] && [ "$h_ready" = "1" ]; then
            rm -f "$STATE_FILE"
            exit 0
        fi
        if [ "$REQUIRE_SAFE" = "1" ]; then
            if [ "$h_motors" = "1" ] || { [ -n "$h_cms" ] && [ "$h_cms" != "grounded" ] && [ "$h_cms" != "damping" ]; }; then
                log_msg "REFUSING rollback while robot is not safely grounded/disarmed (motor_output_enabled=$h_motors cms_state=${h_cms:-unknown})"
                exit 0
            fi
        fi
    fi
fi

now="$(date +%s)"
prev_target=""
first_ts="$now"
count=0
last_rollback_ts=0
if [ -f "$STATE_FILE" ]; then
    read -r prev_target first_ts count last_rollback_ts < "$STATE_FILE" || true
    first_ts="${first_ts:-$now}"
    count="${count:-0}"
    last_rollback_ts="${last_rollback_ts:-0}"
fi

# 2. Anti-loop cooldown guard after a recent watchdog rollback.
if [ "$last_rollback_ts" -gt 0 ] && [ $((now - last_rollback_ts)) -lt "$COOLDOWN_SEC" ]; then
    log_msg "Within ${COOLDOWN_SEC}s post-rollback cooldown (last=${last_rollback_ts}); skipping to prevent rollback loop"
    exit 0
fi

if [ "$ON_FAILURE" = "1" ]; then
    first_ts="$now"
    count="$MAX_FAILS"
elif [ "$prev_target" != "$cur_target" ] || [ $((now - first_ts)) -gt "$WINDOW_SEC" ]; then
    first_ts="$now"
    count=1
else
    count=$((count + 1))
fi

write_state_atomic "$cur_target" "$first_ts" "$count" "$last_rollback_ts"

if [ "$count" -lt "$MAX_FAILS" ]; then
    log_msg "Health check failure $count/$MAX_FAILS for $cur_target (window=${WINDOW_SEC}s)"
    exit 0
fi

# 3. Select a valid, distinct rollback target (last-known-good -> previous-good -> newest release).
is_valid_release_dir() {
    local dir="$1"
    [ -n "$dir" ] && [ -d "$dir" ] && [ "$dir" != "$cur_target" ] && [ -x "$dir/bin/doso-brainstem" ]
}

rollback_target=""
for link_path in "$LKG_LINK" "$PREV_LINK"; do
    cand="$(readlink -f "$link_path" 2>/dev/null || true)"
    if is_valid_release_dir "$cand"; then
        rollback_target="$cand"
        break
    fi
done

if [ -z "$rollback_target" ] && [ -d "$RELEASES_DIR" ]; then
    while IFS= read -r dir; do
        cand="$(readlink -f "$dir" 2>/dev/null || true)"
        if is_valid_release_dir "$cand"; then
            rollback_target="$cand"
            break
        fi
    done < <(ls -1dt "$RELEASES_DIR"/*/ 2>/dev/null || true)
fi

if [ -z "$rollback_target" ]; then
    log_msg "CRITICAL: No valid rollback release found distinct from $cur_target"
    exit 1
fi

log_msg "Release $cur_target failed $count checks (on_failure=$ON_FAILURE); auto-rolling back to $rollback_target"
ln -sfn "$rollback_target" "$CURRENT_LINK"
write_state_atomic "$rollback_target" "$now" 0 "$now"

if [ "$SKIP_SYSTEMCTL" != "1" ]; then
    systemctl reset-failed "$UNIT_NAME" || true
    systemctl restart "$UNIT_NAME"
fi
