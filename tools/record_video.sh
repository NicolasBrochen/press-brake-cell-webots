#!/usr/bin/env bash
# Record the video of one cycle of the cell with Webots for Windows (owner: agent A).
#
#   tools/record_video.sh U              docs/cycle_U.mp4 + docs/cycle_U.jpg   (project taken from git HEAD)
#   tools/record_video.sh Z --worktree   docs/cycle_Z.mp4 + .jpg from the files on disk (world bending_cell_Z.wbt)
#   tools/record_video.sh U --preview    25x time-lapse in the build folder only, to check the framing
#
# Own build folder %LOCALAPPDATA%\Temp\plieuse-video: never touches plieuse-build nor a Webots already open.
# The video shows manufacturer / community CAD models: do not publish it without the user's agreement.
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
WIN_WEBOTS=${WIN_WEBOTS:-"/mnt/c/Program Files/Webots/msys64/mingw64/bin/webots.exe"}
die() { echo "✗ $*" >&2; exit 1; }

PART=${1:-U}; shift || true
SOURCE=head ACCEL=1
for option in "$@"; do
  case "$option" in
    --worktree) SOURCE=worktree ;;
    --preview) ACCEL=${PREVIEW_ACCEL:-25} ;;
    *) die "usage: tools/record_video.sh U|Z [--worktree] [--preview]" ;;
  esac
done
case "$PART" in
  U) WORLD=bending_cell.wbt ;;
  Z) WORLD=bending_cell_Z.wbt ;;
  *) die "part U or Z" ;;
esac

[ -f "$WIN_WEBOTS" ] || die "Webots for Windows not found: $WIN_WEBOTS"
LOCALAPPDATA_WIN=$(cd /mnt/c && cmd.exe /c 'echo %LOCALAPPDATA%' 2>/dev/null | tr -d '\r')
LOCALAPPDATA_DIR=$(wslpath -u "$LOCALAPPDATA_WIN")
WIN_PY=$(ls -d "$LOCALAPPDATA_DIR"/Programs/Python/Python3* 2>/dev/null | sort -V | tail -1 || true)
[ -n "$WIN_PY" ] || die "Windows Python not found"
BUILD="$LOCALAPPDATA_DIR/Temp/plieuse-video"

rm -rf "$BUILD"
mkdir -p "$BUILD"
if [ "$SOURCE" = head ]; then
  git -C "$ROOT" archive HEAD controllers protos worlds | tar -x -C "$BUILD"
else
  cp -r "$ROOT/controllers" "$ROOT/protos" "$ROOT/worlds" "$BUILD/"
fi
for mesh in amada onrobot_vgp20; do                       # also in git now; kept for older checkouts
  cp -r "$ROOT/protos/meshes/$mesh" "$BUILD/protos/meshes/"
done
rm -rf "$BUILD/controllers/video_recorder"
cp -r "$ROOT/controllers/video_recorder" "$BUILD/controllers/"
find "$BUILD" -name __pycache__ -prune -exec rm -rf {} +
[ -f "$BUILD/worlds/$WORLD" ] || die "worlds/$WORLD is missing"

MOVIE="$BUILD/cycle_$PART.mp4"
python3 - "$BUILD/worlds/$WORLD" "$(wslpath -m "$MOVIE")" "$ACCEL" "$PART" <<'EOF'
import os
import re
import sys

world, movie, accel, part = sys.argv[1:]
# build copy only: lock the sheet, otherwise Webots draws its selection handles on the blank it regenerates
sheet = os.path.join(os.path.dirname(world), "..", "protos", "BentSheet.proto")
proto = open(sheet, encoding="utf-8").read()
proto, n_root = re.subn(r"(\n  Solid \{\n)", r"\1    locked TRUE\n", proto, count=1)
n_panel = proto.count("' Solid {' + pose")
proto = proto.replace("' Solid {' + pose", "' Solid { locked TRUE' + pose")
assert n_root == 1 and n_panel == 1, "BentSheet.proto changed: update the lock patch (%d, %d)" % (n_root, n_panel)
open(sheet, "w", encoding="utf-8").write(proto)
text = open(world, encoding="utf-8").read()
text, n1 = re.subn(r"^WorldInfo \{", "WorldInfo {\n  FPS 25", text, count=1, flags=re.M)
text, n2 = re.subn(r"^Viewpoint \{", "DEF VIEWPOINT Viewpoint {", text, count=1, flags=re.M)
assert n1 == 1 and n2 == 1, "WorldInfo / Viewpoint not found"
text += ('\nRobot {\n  name "video recorder"\n  controller "video_recorder"\n  controllerArgs [ "%s" "%s" "%s" ]\n'
         '  supervisor TRUE\n  children [\n%s  ]\n}\n') % (
    movie, accel, part, "".join('    Receiver { name "rx%d" channel %d }\n' % (c, c) for c in (1, 2, 4, 5)))
open(world, "w", encoding="utf-8").write(text)
EOF

printf '@echo off\r\nset "PATH=%s;%%PATH%%"\r\nset "CELL_PLC_QUIT="\r\nset "BENDING_PART=%s"\r\n"%s" --batch --mode=fast --stdout --stderr --port=1240 "%%~dp0worlds\\%s"\r\n' \
  "$(wslpath -w "$WIN_PY")" "$PART" "$(wslpath -w "$WIN_WEBOTS")" "$WORLD" > "$BUILD/record.bat"
LOG="$BUILD/record.log"
cd "$BUILD"
set +e
timeout "${WEBOTS_TIMEOUT:-1800}" cmd.exe /c record.bat 2>&1 | tr -d '\r' | tee "$LOG"
STATUS=${PIPESTATUS[0]}
set -e
[ "$STATUS" = 0 ] || die "Webots exit status $STATUS (log: $LOG)"
[ -s "$MOVIE" ] || die "no video produced (log: $LOG)"
grep -q "\[video\] movie ready" "$LOG" || die "incomplete recording (log: $LOG)"

if [ "$ACCEL" != 1 ]; then
  echo "✓ preview: $MOVIE"
  exit 0
fi
OUT="$ROOT/docs/cycle_$PART.mp4"
ffmpeg -loglevel error -y -i "$MOVIE" -vf "scale=in_range=full:out_range=tv,format=yuv420p" -color_range tv \
  -c:v libx264 -crf 23 -preset slow -movflags +faststart -an "$OUT"      # limited range: plays right everywhere
# still picture: during a bend (0.9 s after its "pinched" event in the press log): the first one for the U, the second
# one, where the Z takes its shape, for the Z; or JPG_T seconds
if [ -z "${JPG_T:-}" ]; then
  BEND=0; [ "$PART" = Z ] && BEND=1
  JPG_T=$(awk -v k="\"k\": $BEND," '/^\[press\].*"pinched"/ && index($0, k) { printf "%.2f", $2 + 0.9; exit }' "$LOG")
  [ -n "$JPG_T" ] || die "no bend found in the log to choose the picture (set JPG_T)"
fi
ffmpeg -loglevel error -y -ss "$JPG_T" -i "$OUT" -frames:v 1 -q:v 3 "$ROOT/docs/cycle_$PART.jpg"
echo "✓ $OUT (+ cycle_$PART.jpg)"
