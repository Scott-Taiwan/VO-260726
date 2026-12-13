#!/bin/bash
# Launch photo_capture_dualcam_GPS_ATT.py in the background: same as
# run_photo_capture_dualcam_GPS.sh, but every photo's file name also gets the
# drone's attitude (roll / pitch / yaw, degrees) at the moment of the shot;
# photo_log.csv also gets the angular rates and, if the gimbal reports it, the
# gimbal attitude. Used to adjust the VO analysis afterwards.
# NEEDS the Pixhawk (default /dev/ttyTHS1 @ 57600) and a GPS fix -- it stops at
# startup if there is none, unless you add --allow-nogps.
# Takes one photo every 2 s, 10 shots, then exits (about 20 s total). Default camera: CAM1.
# Keeps running even if the SSH session / terminal that started it closes or hangs:
# output goes ONLY to logs/*.log; the terminal just follows it with tail -f (Ctrl+C = stop watching).
#
# File name: PHOTO_<yyyymmddhhmmss>_<nn>_cam<0|1>_<lat>_<lon>_<relative height>m_R<roll>_P<pitch>_Y<yaw>.png
#   e.g.     PHOTO_20261204101530_01_cam1_25.0874717_121.6001959_50.25m_R+1.2_P-3.4_Y123.4.png
#
# Usage:
#   ./run_photo_capture_dualcam_GPS_ATT.sh                          # 10 shots, every 2 s
#   ./run_photo_capture_dualcam_GPS_ATT.sh --shots 300 --interval 1 # any extra args override the defaults
#   ./run_photo_capture_dualcam_GPS_ATT.sh --cam 0                  # use the camera on CAM0 (default CAM1)
#   ./run_photo_capture_dualcam_GPS_ATT.sh --cam both               # CAM0 + CAM1 together, each shot
#   ./run_photo_capture_dualcam_GPS_ATT.sh --exposure-ms 1 3        # shutter range 1-3 ms (default 1-5)
#   ./run_photo_capture_dualcam_GPS_ATT.sh --tnr-mode 1 --tnr-strength 0  # TNR on, moderate (default: TNR OFF)
#   ./run_photo_capture_dualcam_GPS_ATT.sh --gps-wait-s 60          # wait longer for the first GPS fix
#   ./run_photo_capture_dualcam_GPS_ATT.sh --att-hz 50              # faster attitude stream (default 20 Hz)
#   ./run_photo_capture_dualcam_GPS_ATT.sh --allow-nogps            # shoot even without Pixhawk / GPS fix
#   ./run_photo_capture_dualcam_GPS_ATT.sh --self-check             # rotate-the-camera check first
#   ./run_photo_capture_dualcam_GPS_ATT.sh help                     # list every parameter
#
#   ./run_photo_capture_dualcam_GPS_ATT.sh status                   # is it running? PID + log path
#   ./run_photo_capture_dualcam_GPS_ATT.sh stop                     # stop it early
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

PROGRAM="photo_capture_dualcam_GPS_ATT.py"
DEFAULT_ARGS=(--interval 2 --shots 10 --port /dev/ttyTHS1 --baud 57600)
PID_FILE="$SCRIPT_DIR/photo_capture_dualcam_GPS_ATT.pid"
LOG_DIR="$SCRIPT_DIR/logs"

status() {
    if [ -f "$PID_FILE" ] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
        echo "Running (PID $(cat "$PID_FILE"))."
        echo "Log: $(cat "$PID_FILE.log")"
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
        # SIGINT, not SIGTERM: photo_capture_dualcam_GPS_ATT.py only releases the camera
        # (cap.release()) on KeyboardInterrupt. A plain SIGTERM kills it
        # before that runs and can leave the CSI camera session wedged.
        kill -INT "$PID"
        # Poll for real exit -- a process stuck in a blocking native camera
        # read may not act on SIGINT.
        for i in $(seq 1 10); do
            if ! kill -0 "$PID" 2>/dev/null; then
                echo "Stopped."
                rm -f "$PID_FILE" "$PID_FILE.log"
                return 0
            fi
            sleep 1
        done
        echo "PID $PID did NOT exit within 10s of SIGINT -- likely stuck in a blocking"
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
esac

if [ -f "$PID_FILE" ] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
    echo "Already running (PID $(cat "$PID_FILE")). Use '$0 stop' first, or '$0 status'."
    exit 1
fi

# Only one program can own the CSI camera at a time.
for pf in vo_flight_capture.pid vo_flight_capture_1s.pid vo_flight_capture_always.pid \
          vo_flight_capture_fix2.pid photo_capture.pid vo_capture_nopx.pid photo_capture_nopx.pid \
          photo_capture_dualcam.pid photo_capture_dualcam_GPS.pid; do
    if [ -f "$pf" ] && kill -0 "$(cat "$pf")" 2>/dev/null; then
        echo "ERROR: another capture program is running (PID $(cat "$pf"), $pf)."
        echo "Stop it first (e.g. ./run_vo_flight_capture.sh stop), then retry."
        exit 1
    fi
done

mkdir -p "$LOG_DIR"
LOG_FILE="$LOG_DIR/photo_capture_dualcam_GPS_ATT_$(date +%Y%m%d_%H%M%S).log"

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
nohup python3 -u "$PROGRAM" "${DEFAULT_ARGS[@]}" "$@" > "$LOG_FILE" 2>&1 < /dev/null &
PID=$!
disown

echo "$PID" > "$PID_FILE"
echo "$LOG_FILE" > "$PID_FILE.log"

echo "Started $PROGRAM in the background (PID $PID)."
echo "Log:            $LOG_FILE"
echo "Check status:   $0 status"
echo "Stop it early:  $0 stop"
echo "Showing the log live below -- Ctrl+C stops WATCHING only, the program keeps running."
echo "Watch again:    tail -f $LOG_FILE"
echo
# --pid: tail exits by itself when the program ends.
tail -n +1 -f --pid="$PID" "$LOG_FILE" || true
