#!/usr/bin/env bash
# Keep one dora dataflow running: start it when it is not Running (after a reboot, a crash, a coordinator
# restart), and REPORT (never act on) a dataflow that reads Running while its health command fails.
#   keep_dataflow.sh NAME DATAFLOW.yml HEALTH_COMMAND [ARGS...]
# The health command is the driver's `status --json`: exit 0 = healthy, 3 = no gateway, 5 = stale status.
# Run by the user unit obsbot-dataflow.service:
#   keep_dataflow.sh obsbot .../dora/dataflow.yml .../dora/bin/obsbot-net status --json
#
# This is netbelt's supervisor (hyper_rgb netbelt/keep_dataflow.sh) made generic, with its recovery removed:
# it NEVER runs `dora stop`, `destroy`, `up` or `down`, and never restarts the coordinator or a daemon.
# WHY (dispatcher, 2026-11-14): the coordinator and the "ubuntu" daemon are shared with the belt, a still belt
# overheats under the halogens, and on Windows dora stops a node with a console-wide Ctrl+C, so any stop is a
# risk to the belt. Node crashes are dora's own job (restart_policy: always). A Running dataflow whose health
# fails is written to $RUN_DIR/NAME.unhealthy (RobotDx shows it) and to the log, for a person to act on.
# WHY a health check and not `dora list` alone: a dataflow can read Running with its nodes gone (netbelt,
# 2026-11-14, a replaced remote daemon).
# WHY a hold file: people and agents stop the dataflow on purpose (redeploy, tests). While
# ~/.local/share/obsbot-net/run/NAME.hold exists, this script neither starts nor recovers anything.
#   pause:   touch ~/.local/share/obsbot-net/run/NAME.hold
#   resume:  rm ~/.local/share/obsbot-net/run/NAME.hold   (run that yourself)
set -uo pipefail
NAME="$1"; DATAFLOW="$2"; shift 2
HEALTH=("$@")
DORA="${DORA:-/home/bam/hyper_rgb/netbelt/.venv/bin/dora}"
RUN_DIR="${HOME}/.local/share/obsbot-net/run"
LOG_DIR="${HOME}/.local/share/obsbot-net/logs"
HOLD="$RUN_DIR/$NAME.hold"
CHECK_S="${KEEP_CHECK_S:-8}"
STALE_CHECKS="${KEEP_STALE_CHECKS:-3}"
mkdir -p "$RUN_DIR" "$LOG_DIR"
cd "$LOG_DIR"
log() { echo "$(date -Is) [$NAME] $*" >&2; }
backoff=10
stale=0

dataflow_running() {
  timeout -s KILL 20 "$DORA" list 2>/dev/null | grep -E "[[:space:]]${NAME}[[:space:]]+Running" >/dev/null
}

start_dataflow() {
  if timeout -s KILL 60 "$DORA" start "$DATAFLOW" --name "$NAME" --detach >&2; then
    log "started"; backoff=10; return 0
  fi
  log "start failed (daemon not connected?); retry in ${backoff}s"
  sleep "$backoff"; backoff=$(( backoff < 120 ? backoff * 2 : 120 )); return 1
}

report_unhealthy() {
  log "UNHEALTHY: Running but the health command failed $stale checks in a row (exit $rc); not touching it"
  printf '{"dataflow": "%s", "since_checks": %d, "exit": %d, "wall": %s}\n' \
    "$NAME" "$stale" "$rc" "$(date +%s)" > "$RUN_DIR/$NAME.unhealthy"
}

log "supervising $DATAFLOW (health: ${HEALTH[*]})"
while true; do
  if [[ -f "$HOLD" ]]; then
    stale=0; sleep 5; continue
  fi
  if ! dataflow_running; then
    stale=0; log "not running: starting"; start_dataflow; sleep "$CHECK_S"; continue
  fi
  timeout -s KILL 15 "${HEALTH[@]}" >/dev/null 2>&1
  rc=$?
  if [[ $rc -eq 0 ]]; then
    if (( stale >= STALE_CHECKS )); then log "healthy again"; fi
    stale=0; rm -f "$RUN_DIR/$NAME.unhealthy"
  else
    stale=$(( stale + 1 ))
    if (( stale < STALE_CHECKS )); then
      log "health command exit $rc, $stale/$STALE_CHECKS"
    elif (( stale == STALE_CHECKS || stale % 75 == 0 )); then
      report_unhealthy  # once, then every ~10 min while it lasts
    fi
  fi
  sleep "$CHECK_S"
done
