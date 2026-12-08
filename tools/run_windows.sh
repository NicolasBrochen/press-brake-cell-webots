#!/usr/bin/env bash
# Run the bending cell with Webots for Windows from WSL (native GPU rendering instead of WSLg).
#
#   tools/run_windows.sh              open worlds/bending_cell.wbt in a Webots window, real time
#   tools/run_windows.sh --batch      production without rendering, fast mode; exit 0 only if no fault and no contact
#   tools/run_windows.sh --copy-only  only copy the project
#   BENDING_PART=Z tools/run_windows.sh [...]   the Z profile (worlds/bending_cell_Z.wbt, folder plieuse-build-Z)
#
# The project is copied to %LOCALAPPDATA%\Temp\plieuse-build (more reliable than a \\wsl.localhost path): controllers,
# protos, the world, and the CAD files behind the cad/ symbolic links (copied again only when they change).
# Environment: BENDING_PART (U by default), WIN_WEBOTS (webots.exe, WSL path), WEBOTS_TIMEOUT (batch limit in seconds, default 900).
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
PART=${BENDING_PART:-U}
case "$PART" in
  U) SUFFIX= ;;
  Z) SUFFIX=_Z ;;
  *) echo "✗ unknown BENDING_PART: $PART (U or Z)" >&2; exit 1 ;;
esac
WORLD=bending_cell$SUFFIX.wbt
WIN_WEBOTS=${WIN_WEBOTS:-"/mnt/c/Program Files/Webots/msys64/mingw64/bin/webots.exe"}
die() { echo "✗ $*" >&2; exit 1; }

MODE=window
case "${1:-}" in
  "") ;;
  --batch) MODE=batch ;;
  --copy-only) MODE=copy ;;
  *) die "usage: tools/run_windows.sh [--batch | --copy-only]" ;;
esac
[ $# -le 1 ] || die "usage: tools/run_windows.sh [--batch | --copy-only]"

command -v cmd.exe >/dev/null && command -v wslpath >/dev/null || die "run this from WSL (cmd.exe and wslpath required)"
[ -f "$WIN_WEBOTS" ] || die "Webots for Windows not found: $WIN_WEBOTS (variable WIN_WEBOTS)"
[ -f "$ROOT/worlds/$WORLD" ] || die "worlds/$WORLD is missing: BENDING_PART=$PART python3 tools/gen_world.py"
for mesh in amada/amada.json onrobot_vgp20/vgp20.json; do
  [ -f "$ROOT/protos/meshes/$mesh" ] || die "missing meshes (not in git): protos/meshes/$mesh, see README.md"
done

LOCALAPPDATA_WIN=$(cd /mnt/c && cmd.exe /c 'echo %LOCALAPPDATA%' 2>/dev/null | tr -d '\r')
[ -n "$LOCALAPPDATA_WIN" ] || die "%LOCALAPPDATA% not found"
LOCALAPPDATA_DIR=$(wslpath -u "$LOCALAPPDATA_WIN")
[ -d "$LOCALAPPDATA_DIR/Temp" ] || die "Windows Temp folder not found: $LOCALAPPDATA_DIR/Temp"
WIN_PY=$(ls -d "$LOCALAPPDATA_DIR"/Programs/Python/Python3* 2>/dev/null | sort -V | tail -1 || true)
[ -n "$WIN_PY" ] || die "Windows Python not found (winget install -e --id Python.Python.3.12)"
BUILD="$LOCALAPPDATA_DIR/Temp/plieuse-build${SUFFIX/_/-}"    # one folder per part: launching one leaves the other

# ---------------------------------------------------------------- copy
mkdir -p "$BUILD/worlds" "$BUILD/cad"
rm -rf "$BUILD/controllers" "$BUILD/protos" ||
  die "cannot replace $BUILD (close the Webots that uses it)"
cp -rL "$ROOT/controllers" "$ROOT/protos" "$BUILD/"
rm -rf "$BUILD"/controllers/mcp_*
find "$BUILD/controllers" -name __pycache__ -prune -exec rm -rf {} +
cp "$ROOT/worlds/$WORLD" "$BUILD/worlds/"
# CAD behind the symbolic links (not read by the simulation); the NTFS "Zone.Identifier" side files are skipped
if [ -d "$ROOT/cad" ]; then
  (cd "$ROOT/cad" && find -L . -type f ! -name '*Zone.Identifier' -print0) | while IFS= read -r -d '' file; do
    mkdir -p "$BUILD/cad/$(dirname "$file")"
    cp -L -u --preserve=timestamps "$ROOT/cad/$file" "$BUILD/cad/$file"
  done
fi
echo "Project copied to $(wslpath -w "$BUILD")"
[ "$MODE" != copy ] || exit 0

# ---------------------------------------------------------------- run
if [ "$MODE" = batch ]; then
  OPTIONS="--batch --minimize --mode=fast --no-rendering --stdout --stderr"
  QUIT=1
else
  OPTIONS="--mode=realtime --stdout --stderr"
  QUIT=
fi
# %~dp0 = folder of the batch file: no quoting problem if the Windows user name has spaces
printf '@echo off\r\nset "PATH=%s;%%PATH%%"\r\nset "CELL_PLC_QUIT=%s"\r\nset "BENDING_PART=%s"\r\n"%s" %s "%%~dp0worlds\\%s"\r\n' \
  "$(wslpath -w "$WIN_PY")" "$QUIT" "$PART" "$(wslpath -w "$WIN_WEBOTS")" "$OPTIONS" "$WORLD" > "$BUILD/webots_run.bat"
cd "$BUILD"

if [ "$MODE" = window ]; then
  cmd.exe /c webots_run.bat | tr -d '\r'
  exit 0
fi

LOG="$BUILD/batch.log"
set +e
timeout "${WEBOTS_TIMEOUT:-900}" cmd.exe /c webots_run.bat 2>&1 | tr -d '\r' | tee "$LOG"
STATUS=${PIPESTATUS[0]}
set -e
[ "$STATUS" != 124 ] || die "timeout; check that no webots-bin.exe of this run is still running"
[ "$STATUS" = 0 ] || die "Webots exited with code $STATUS (log: $LOG)"
grep -q "faults: none ; arm contacts: 0" "$LOG" || die "no summary without fault and contact (log: $LOG)"
echo "✓ batch run passed (log: $(wslpath -w "$LOG"))"
