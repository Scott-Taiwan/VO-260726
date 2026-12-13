#!/bin/bash
# Launch photo_capture_dualcam_GPS_ATT_VO_imghead_MP.py in the background: photos from both cameras + GPS +
# attitude, PLUS live visual odometry on CAM1, SHOWN LIVE IN MISSION PLANNER (DualPosition.dll plugin:
# red line = VO, normal flight track = real GPS; display only, the Pixhawk does not fly by it), with the settings found best in the 2026-12-09 flights:
#   * heading from the images (start anchor + image-integrated rotation), not the compass every frame
#   * CAM1 mount yaw -7 deg
#   * no GPS alignment: the absolute heading is anchored ONCE to the mean compass over the first
#     20 horizontal-flight VO steps (above 10 m, >= 1 m/s), then the compass is no longer used
#   * VO origin = GPS position at TAKE-OFF (first photo >= 2 m, --origin-reset-alt), not at program start:
#     moving the drone on the ground after starting no longer offsets the VO (20261213A: 17.6 m)
# File names: NO gimbal angles any more; CAM1 photos get the VO position and its error vs GPS:
#   PHOTO_<time>_<nn>_cam1_<lat>_<lon>_<relalt>m_R<roll>_P<pitch>_Y<yaw>_VO<vo_lat>_<vo_lon>_E<err>m.png
#   (_VOfail = VO step failed, _VOskip = VO busy, _Enogps = no GPS to compare)
# VO log -> vo_log.csv in the run folder. NEEDS the Pixhawk (default /dev/ttyTHS1 @ 57600).
# Keeps running even if the SSH session / terminal that started it closes or hangs:
# output goes ONLY to logs/*.log; the terminal just follows it with tail -f (Ctrl+C = stop watching).
#
# Defaults = the 12/09A flight setup:
#   --cam both --calib1 calib_cam1.json --exposure-ms 1 5 --shots 300 --interval 1 --self-check
#   (VO defaults in the program: --mount-yaw0 -7 --mount-yaw1 -7 --heading image --anchor-frames 20
#    --anchor-min-alt 10 --anchor-min-speed 1 --origin-reset-alt 2)
# Anything you add overrides the default of the same option.
#
# Usage:
#   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh                       # 12/09A setup, new VO
#   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh --shots 600           # longer flight
#   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh --mount-yaw1 -5       # another measured mount yaw
#   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh --heading compass     # old VO behaviour (comparison)
#   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh --origin-reset-alt 0  # VO origin = first photo (old behaviour)
#   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh --calib1 photo_obtained/calib/<run>/calib_cam1.json
#   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh --no-self-check       # skip the camera self-check
#   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh help                  # list every parameter
#
#   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh mptest 60             # ground test, no cameras: 60 s, red dot 5 m north of the drone
#   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh status                # is it running? PID + log path
#   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh stop                  # stop it early
#   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh replay <run folder>   # re-run the VO offline on a
#                                                                           # recorded folder, score vs GPS
#   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh plot <run folder>     # route map GPS vs VO (red) from the
#                                                                           # file names -> <folder>/VO_route_cam1.png
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

PROGRAM="photo_capture_dualcam_GPS_ATT_VO_imghead_MP.py"
DEFAULT_ARGS=(--port /dev/ttyTHS1 --baud 57600 --cam both --calib1 calib_cam1.json
              --exposure-ms 1 5 --shots 300 --interval 1 --self-check)
PID_FILE="$SCRIPT_DIR/photo_capture_dualcam_GPS_ATT_VO_imghead_MP.pid"
LOG_DIR="$SCRIPT_DIR/logs"

status() {
    if [ -f "$PID_FILE" ] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
        echo "Running (PID $(cat "$PID_FILE"))."
        echo "Log: $(cat "$PID_FILE.log")"
        echo "Last VO lines:"
        grep -E "VO cam|anchor|MP:|Mission Planner" "$(cat "$PID_FILE.log")" 2>/dev/null | tail -n 3 || true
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
            echo "Usage: $0 replay <run folder> [replay_vo_imghead.py options, e.g. --mount-yaw -5]"
            exit 1
        fi
        exec python3 replay_vo_imghead.py --quiet "$@" ;;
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
for f in "$PROGRAM" photo_capture_dualcam_GPS_ATT_VO_imghead.py vo_imghead.py camera_calib.py; do
    if [ ! -f "$f" ]; then echo "ERROR: $f is missing in $SCRIPT_DIR"; exit 1; fi
done

# Only one program can own the CSI camera at a time.
for pf in vo_flight_capture.pid vo_flight_capture_1s.pid vo_flight_capture_always.pid \
          vo_flight_capture_fix2.pid photo_capture.pid vo_capture_nopx.pid photo_capture_nopx.pid \
          photo_capture_dualcam.pid photo_capture_dualcam_GPS.pid \
          photo_capture_dualcam_GPS_ATT.pid photo_capture_dualcam_GPS_ATT_VO.pid \
          photo_capture_dualcam_GPS_ATT_VO_imghead.pid; do
    if [ -f "$pf" ] && kill -0 "$(cat "$pf")" 2>/dev/null; then
        echo "ERROR: another capture program is running (PID $(cat "$pf"), $pf)."
        echo "Stop it first (e.g. ./run_photo_capture_dualcam_GPS_ATT_VO.sh stop), then retry."
        exit 1
    fi
done

mkdir -p "$LOG_DIR"
LOG_FILE="$LOG_DIR/photo_capture_dualcam_GPS_ATT_VO_imghead_MP_$(date +%Y%m%d_%H%M%S).log"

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
