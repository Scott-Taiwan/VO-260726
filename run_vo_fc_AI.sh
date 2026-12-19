#!/bin/bash
# run_vo_fc_AI.sh -- AI (Claude) version of run_vo_fc.sh for review 20261219b: runs vo_fc_AI.py
#   (-> vo_cap_AI.py -> vo_core_AI.py). run_vo_fc.sh / vo_fc.py / vo_cap.py / vo_core.py are left unchanged.
#   Same options; optional Pixhawk script vo_failsafe.lua. Also refuses to start while vo_fc.pid runs.
# run_vo_fc.sh -- launcher of vo_fc.py (new short-named program set, 2026-12-13; copy of
# run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh, which is kept unchanged):
#   vo_fc.py = vo_cap.py (photos both cameras + GPS + attitude + live VO on CAM1, vo_core.py)
#            + VO shown live in Mission Planner (DualPosition.dll: red line = VO)
#            + NEW --vo-to-fc off|gps2|nav: the VO position also sent to the Pixhawk as GPS 2 (GPS_INPUT)
#                off   (default) display only, as the old program
#                gps2  standby GPS: the Pixhawk keeps its real GPS and switches to VO only if that loses its fix
#                nav   after take-off (>= 2 m) + 5 good VO steps + heading anchor locked the program sets
#                      GPS_AUTO_SWITCH 0, GPS_PRIMARY 1: the drone navigates on the VO; VO lost -> GPS_PRIMARY 0
#                      and GPS 1 for the rest of the run (--fc-renav: take the VO again); old values back at the end
#                      (20261219 fixes: VO origin = real GPS 1, failed-step yaw bridge = gyro)
#              Pixhawk: GPS2_TYPE 14 (reboot), EK3_SRC1_POSXY 3, EK3_SRC1_VELXY 3, EK3_SRC1_POSZ 1.
#              Try it in SITL first (sitl_vo_fc.py). START THE PROGRAM BEFORE ARMING (GPS 2 must be present).
# VO settings: heading from the images (anchored once to the compass over 20 horizontal steps), mount yaw
# -7 deg, VO origin = GPS position at take-off (first photo >= 2 m), failed steps bridged (compass change)
# and filled (recent mean velocity, <= 3 s).
# Run folders: photo_obtained/<time>_vo_cam<N>/ (vo_log.csv, photo_log.csv; vo_fc_log.csv = what was sent to
# the Pixhawk). NEEDS the Pixhawk (default /dev/ttyTHS1 @ 57600).
# Output goes ONLY to logs/vo_fc_*.log; the terminal just follows it with tail -f (Ctrl+C = stop watching).
#
# Defaults: --cam both --calib1 calib_cam1.json --exposure-ms 1 5 --shots 300 --interval 1 --self-check
# Anything you add overrides the default of the same option.
#
# Usage:
#   ./run_vo_fc_AI.sh                          # display only (as the old program)
#   ./run_vo_fc_AI.sh --vo-to-fc gps2          # + VO as standby GPS 2
#   ./run_vo_fc_AI.sh --vo-to-fc nav           # + navigate on the VO after take-off
#   ./run_vo_fc_AI.sh --shots 600              # longer flight
#   ./run_vo_fc_AI.sh --no-self-check          # skip the camera self-check
#   ./run_vo_fc_AI.sh help                     # list every parameter
#   ./run_vo_fc_AI.sh mptest 60                # ground test, no cameras: red dot 5 m north of the drone
#   ./run_vo_fc_AI.sh status | stop
#   ./run_vo_fc_AI.sh replay <run> --bin <BIN>  # re-run the VO offline through the NEW path (replay_vo_fc_AI.py)
#   ./run_vo_fc_AI.sh plot <run folder>        # route map GPS vs VO
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

PROGRAM="vo_fc_AI.py"
DEFAULT_ARGS=(--port /dev/ttyTHS1 --baud 57600 --cam both --calib1 calib_cam1.json
              --exposure-ms 1 5 --shots 300 --interval 1 --self-check)
PID_FILE="$SCRIPT_DIR/vo_fc_AI.pid"
LOG_DIR="$SCRIPT_DIR/logs"

status() {
    if [ -f "$PID_FILE" ] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
        echo "Running (PID $(cat "$PID_FILE"))."
        echo "Log: $(cat "$PID_FILE.log")"
        echo "Last VO lines:"
        grep -E "VO cam|anchor|MP:|Mission Planner|FC:" "$(cat "$PID_FILE.log")" 2>/dev/null | tail -n 3 || true
    else
        echo "Not running."
        [ -f "$PID_FILE.log" ] && echo "Last log: $(cat "$PID_FILE.log")"
        rm -f "$PID_FILE"
    fi
}

stop() {
    if [ -f "$PID_FILE" ] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
        PID="$(cat "$PID_FILE")"
        echo "Stopping PID $PID ..."
        # SIGINT, not SIGTERM: the program only releases the camera (cap.release()) and finishes the
        # VO queue (renaming the last photos) on KeyboardInterrupt. A plain SIGTERM kills it before
        # that runs and can leave the CSI camera session wedged.
        kill -INT "$PID"
        # Poll for real exit -- the VO queue (up to 8 photos, ~0.35 s each) is finished first.
        for i in $(seq 1 20); do
            if ! kill -0 "$PID" 2>/dev/null; then
                echo "Stopped."
                rm -f "$PID_FILE" "$PID_FILE.log"
                return 0
            fi
            sleep 1
        done
        echo "PID $PID did NOT exit within 20s of SIGINT -- likely stuck in a blocking"
        echo "native call (e.g. a wedged camera read). Escalating to kill -9 (camera"
        echo "will NOT be cleanly released; you may need 'sudo systemctl restart"
        echo "nvargus-daemon' or a reboot before the camera works again)."
        kill -9 "$PID" 2>/dev/null
        sleep 1
        if kill -0 "$PID" 2>/dev/null; then
            echo "ERROR: PID $PID survived kill -9 -- likely in an uninterruptible kernel"
            echo "wait (D state). Check 'ps -o stat -p $PID'."
            return 1
        fi
        echo "Force-killed."
        rm -f "$PID_FILE" "$PID_FILE.log"
        return 0
    else
        echo "Not running."
        rm -f "$PID_FILE"
    fi
}

case "${1:-}" in
    help)   python3 "$PROGRAM" --help; exit 0 ;;
    status) status; exit 0 ;;
    stop)   stop; exit 0 ;;
    mptest)
        shift
        if [ -f "$PID_FILE" ] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
            echo "The program is running and owns the Pixhawk port. Use '$0 stop' first."; exit 1
        fi
        SECS="${1:-60}"; [ $# -gt 0 ] && shift
        exec python3 -u "$PROGRAM" --mp-test "$SECS" --port /dev/ttyTHS1 --baud 57600 "$@" ;;
    replay)
        shift
        if [ $# -lt 1 ]; then
            echo "Usage: $0 replay <run folder> --bin <Pixhawk .BIN of that flight> [--out DIR]"
            echo "       (replay_vo_fc_AI.py: the NEW VO path vo_fc_AI -> vo_cap_AI -> vo_core_AI, step gate on;"
            echo "        the old one-line replay: python3 replay_vo_imghead.py --quiet <run folder>)"
            exit 1
        fi
        exec python3 replay_vo_fc_AI.py "$@" ;;
    plot)
        shift
        if [ $# -lt 1 ]; then
            echo "Usage: $0 plot <run folder> [plot_vo_route.py options, e.g. --label-every 20]"
            exit 1
        fi
        exec python3 plot_vo_route.py "$@" ;;
esac

if [ -f "$PID_FILE" ] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
    echo "Already running (PID $(cat "$PID_FILE")). Use '$0 stop' first, or '$0 status'."
    exit 1
fi

# --no-self-check: drop --self-check from the defaults (argparse cannot switch a flag off again)
USER_ARGS=()
SELF_CHECK=1
for a in "$@"; do
    if [ "$a" = "--no-self-check" ]; then SELF_CHECK=0; else USER_ARGS+=("$a"); fi
done
ARGS=()
for a in "${DEFAULT_ARGS[@]}"; do
    if [ "$a" = "--self-check" ] && [ "$SELF_CHECK" = 0 ]; then continue; fi
    ARGS+=("$a")
done
ARGS+=(${USER_ARGS[@]+"${USER_ARGS[@]}"})

# The calibration file VO uses (the last --calib1 given wins, as in argparse) must exist.
CALIB1=""
for ((i = 0; i < ${#ARGS[@]}; i++)); do
    if [ "${ARGS[$i]}" = "--calib1" ] && [ $((i + 1)) -lt ${#ARGS[@]} ]; then CALIB1="${ARGS[$((i + 1))]}"; fi
done
if [ -n "$CALIB1" ] && [ ! -f "$CALIB1" ]; then
    echo "ERROR: CAM1 calibration file not found: $CALIB1"
    echo "Give the right one with --calib1 <file>, e.g. one under photo_obtained/calib/*/calib_cam1.json:"
    ls photo_obtained/calib/*/calib_cam1.json 2>/dev/null | head -n 5 || true
    exit 1
fi
for f in "$PROGRAM" vo_cap_AI.py vo_core_AI.py camera_calib.py; do
    if [ ! -f "$f" ]; then echo "ERROR: $f is missing in $SCRIPT_DIR"; exit 1; fi
done

# Only one program can own the CSI camera at a time.
for pf in vo_flight_capture.pid vo_flight_capture_1s.pid vo_flight_capture_always.pid \
          vo_flight_capture_fix2.pid photo_capture.pid vo_capture_nopx.pid photo_capture_nopx.pid \
          photo_capture_dualcam.pid photo_capture_dualcam_GPS.pid \
          photo_capture_dualcam_GPS_ATT.pid photo_capture_dualcam_GPS_ATT_VO.pid \
          photo_capture_dualcam_GPS_ATT_VO_imghead.pid photo_capture_dualcam_GPS_ATT_VO_imghead_MP.pid vo_fc.pid; do
    if [ -f "$pf" ] && kill -0 "$(cat "$pf")" 2>/dev/null; then
        echo "ERROR: another capture program is running (PID $(cat "$pf"), $pf)."
        echo "Stop it first (e.g. ./run_photo_capture_dualcam_GPS_ATT_VO.sh stop), then retry."
        exit 1
    fi
done

mkdir -p "$LOG_DIR"
LOG_FILE="$LOG_DIR/vo_fc_AI_$(date +%Y%m%d_%H%M%S).log"

# python3 writes ONLY to the log file -- never to the terminal, not even through tee.
# 20261213B: the output went through `tee` to the SSH terminal as well; the terminal
# stalled (connection hung, not closed) 3 s before take-off, tee blocked writing to
# it, python3's print() filled the 64 KiB pipe to tee and then blocked -> photos,
# VO and the Mission Planner feed all froze at 50 m in the air, and the log file
# stopped at shot 72. A plain file write cannot block on the network.
# The live view below is a separate `tail -f` reading the file: if the terminal
# stalls or closes, only tail is affected.
# set -m (job control): without it, bash starts `&` jobs in a script with
# SIGINT *ignored*, and Python inherits that -- so `stop`'s kill -INT would
# be silently dropped and never reach the KeyboardInterrupt/cap.release()
# cleanup. Job control also puts python3 in its own process group, so Ctrl+C
# in this terminal stops the tail below, not the program.
set -m
nohup python3 -u "$PROGRAM" "${ARGS[@]}" > "$LOG_FILE" 2>&1 < /dev/null &
PID=$!
disown

echo "$PID" > "$PID_FILE"
echo "$LOG_FILE" > "$PID_FILE.log"

echo "Started $PROGRAM in the background (PID $PID)."
echo "Arguments:      ${ARGS[*]}"
echo "Log:            $LOG_FILE"
echo "Check status:   $0 status"
echo "Stop it early:  $0 stop"
echo "Showing the log live below -- Ctrl+C stops WATCHING only, the program keeps running."
echo "Watch again:    tail -f $LOG_FILE"
echo
# --pid: tail exits by itself when the program ends.
tail -n +1 -f --pid="$PID" "$LOG_FILE" || true
