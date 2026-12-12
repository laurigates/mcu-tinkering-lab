#!/usr/bin/env bash
# Kiss-cut one printed sticker page on a Silhouette Portrait 2 (AutoBlade),
# headless, through inkscape-silhouette's sendto_silhouette.py.
#
#   tools/labels/cut.sh <cut-pN.svg> <plan.json>
#
# The registration-mark geometry is read from plan.json, the same numbers
# labels.typ printed, so the CLI flags cannot drift from the print.
#
# Environment (just labels::cut sets these from its arguments):
#   DRY_RUN=true    send nothing; write the command stream to <svg>.cmd and a log
#   DEPTH=1         AutoBlade depth 0-10 (sticker paper: 1; raise if it does not cut through the face),
#                   or keep: send no depth and cut at whatever the blade is set to.
#                   Use keep for a later job on a sheet once the blade window has
#                   been read (#1135)
#   PRESSURE=10     force 1-33, or 0 for the media default (20 for sticker sheet,
#                   which marked the liner under some cuts)
#   SPEED=0         1-10, or 0 for the media default
#   MEDIA=134       inkscape-silhouette's "Sticker Sheet" preset
#   MAT=portrait_8x12, or no_mat for a plan built with [sheet] mat = false
#   SILHOUETTE_HOME=~/.cache/inkscape-silhouette   (setup-cutter.sh installs there)
#   LABEL_MARK_TOP=20   mm from the machine origin, in the feed direction, to
#                       where the mark search starts. The sheet sits on the
#                       mat behind the mat's border, and from 0 the Portrait 2
#                       gave up before feeding in to the square; from 20 it
#                       found the marks and the cut landed on the sticker
#                       (default 0 for a matless plan, which has no border)
#   LABEL_MARK_LEFT=0   the same across the sheet
#   LABEL_READY_WAIT=30 seconds to wait for the cutter to report "ready" before
#                       a job; sendto.py refuses the job otherwise (#1135)
#
# Connection (exported by the caller; a dry run ignores it and never connects):
#   LABEL_CUTTER=usb          usb (default), ble (Bluetooth LE) or bluetooth
#                             (Classic RFCOMM, which the driver has on Linux and
#                             Windows only)
#   LABEL_CUTTER_NAME=PORTRAIT2   ble: advertised name, exact or a substring of it
#   LABEL_CUTTER_ID=          ble: local identifier from scan-cutter.sh, used
#                             in place of the name (a per-computer UUID on macOS)
#   LABEL_CUTTER_ADDR=        bluetooth: the paired cutter's MAC address
set -euo pipefail

svg=${1:?usage: cut.sh <cut-pN.svg> <plan.json>}
plan=${2:?usage: cut.sh <cut-pN.svg> <plan.json>}
home=${SILHOUETTE_HOME:-$HOME/.cache/inkscape-silhouette}
python=$home/venv/bin/python
driver=$home/src/sendto_silhouette.py
if [ ! -x "$python" ] || [ ! -f "$driver" ]; then
    echo "error: no driver at $home; run: just labels::setup" >&2
    exit 1
fi

# x y w l of the marks, from the plan, and where the mark search starts.
# The driver starts the search at (regorigin - 10 mm) from the machine origin
# and places the cut at (offset - regorigin). Adding the same distance to both
# moves the search start and leaves the cut where it was.
# A plan built for a sheet without the mat ([sheet] mat = false) has no mat
# border to search past.
matless=$(python3 -c '
import json, sys
print("true" if json.load(open(sys.argv[1])).get("mat", True) is False else "false")
' "$plan")
if [ "$matless" = "true" ]; then
    mark_top=${LABEL_MARK_TOP:-0}
    mat=${MAT:-no_mat}
else
    mark_top=${LABEL_MARK_TOP:-20}
    mat=${MAT:-portrait_8x12}
fi
mark_left=${LABEL_MARK_LEFT:-0}
if ! reg=$(python3 -c '
import json, sys
m = json.load(open(sys.argv[1]))["regmarks"]
top, left = float(sys.argv[2]), float(sys.argv[3])
print(m["x"] + left, m["y"] + top, m["w"], m["l"], left, top)
' "$plan" "$mark_top" "$mark_left"); then
    echo "error: LABEL_MARK_TOP ('$mark_top') and LABEL_MARK_LEFT ('$mark_left') must be numbers, in mm" >&2
    exit 1
fi
read -r rx ry rw rl xoff yoff <<<"$reg"

# DEPTH=keep cuts with the plain cut tool, so the driver sends no depth; with
# --tool=autoblade it would send the media preset's depth instead.
depth=${DEPTH:-1}
case "$depth" in
    keep) tool_args=(--tool=cut) ;;
    [0-9] | 10) tool_args=(--tool=autoblade --depth="$depth") ;;
    *)
        echo "error: DEPTH is '$depth'; use 0-10, or keep to send no depth" >&2
        exit 1
        ;;
esac

args=(
    --preview=False
    "${tool_args[@]}"
    --media="${MEDIA:-134}"
    --pressure="${PRESSURE:-10}"
    --speed="${SPEED:-0}"
    --cuttingmat="$mat"
    --regmark=True
    --regsearch=True
    --regoriginx="$rx" --regoriginy="$ry"
    --regwidth="$rw" --reglength="$rl"
    --x_off="$xoff" --y_off="$yoff"
    # The driver's default, "below", ends a job by feeding to the bottom of the
    # cut and making that the new origin. The next job on the same sheet then
    # searches for the marks that much further in, and the second or third
    # job fails with reply -1. "start" returns the mat to where the job began.
    --endposition=start
    --logfile="${svg%.svg}.log"
)
if [ "${DRY_RUN:-false}" = "true" ]; then
    # No machine: name the model so the driver builds the Portrait 2 command stream.
    args+=(--dry_run=True --force_hardware=Silhouette_Portrait2 --cmdfile="${svg%.svg}.cmd")
else
    args+=(--wait=True)
    # Over USB the driver knows the model from the product id. Over Bluetooth
    # it reads it from the firmware reply ("Portrait 2 V1.20" is recognised
    # since inkscape-silhouette#404). A reply it does not recognise would leave
    # it with no model, and a model-less job sends no AutoBlade depth, so the
    # Portrait 2 is still named here, as the dry run does.
    case "${LABEL_CUTTER:-usb}" in
        usb) ;;
        ble)
            args+=(--connection_type=ble --force_hardware=Silhouette_Portrait2)
            if [ -n "${LABEL_CUTTER_ID:-}" ]; then
                args+=(--bluetooth_identifier="$LABEL_CUTTER_ID")
            else
                args+=(--bluetooth_name="${LABEL_CUTTER_NAME:-PORTRAIT2}")
            fi
            ;;
        bluetooth)
            if [ -z "${LABEL_CUTTER_ADDR:-}" ]; then
                echo "error: LABEL_CUTTER=bluetooth needs LABEL_CUTTER_ADDR, the paired cutter's MAC address" >&2
                exit 1
            fi
            args+=(--connection_type=bluetooth --force_hardware=Silhouette_Portrait2
                --bluetooth_addr="$LABEL_CUTTER_ADDR")
            ;;
        *)
            echo "error: LABEL_CUTTER is '${LABEL_CUTTER}'; use usb, ble or bluetooth" >&2
            exit 1
            ;;
    esac
fi

echo "regmarks: origin ($rx, $ry) mm, mark to mark $rw x $rl mm"
# sendto.py waits for "ready", exits non-zero on a driver error, and keeps a
# dry run off an attached cutter.
"$python" "$(dirname "$0")/sendto.py" "$driver" "${args[@]}" "$svg"
if [ "${DRY_RUN:-false}" = "true" ]; then
    echo "dry run: commands in ${svg%.svg}.cmd, log in ${svg%.svg}.log"
fi
