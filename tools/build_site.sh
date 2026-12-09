#!/usr/bin/env bash
# Builds site/: Webots HTML5 animations of the cell (interactive 3D, plays in any browser), one page per part.
#   tools/build_site.sh                 U and Z (END=180 simulated seconds by default: two parts each)
#   PARTS="U" END=100 tools/build_site.sh
#   NO_RECORD=1 tools/build_site.sh     only redo the page layout (description, index, thumbnails, assets)
# Runs Webots for Windows from WSL (own build folder %LOCALAPPDATA%\Temp\plieuse-site), Linux Webots otherwise.
# Publish: site/ is git-ignored on main and committed alone on the gh-pages branch.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
PARTS=${PARTS:-"U Z"}
END=${END:-180}
STEP=${STEP:-16}                  # time step of the recording (ms): keeps the animation files small
WIN_WEBOTS="/mnt/c/Program Files/Webots/msys64/mingw64/bin/webots.exe"
die() { echo "✗ $*" >&2; exit 1; }
mkdir -p "$ROOT/site"

if [ -z "${NO_RECORD:-}" ]; then
  if grep -qi microsoft /proc/version 2>/dev/null && [ -x "$WIN_WEBOTS" ] && [ "${WEBOTS_MODE:-windows}" = windows ]; then
    LOCALAPPDATA_DIR=$(wslpath -u "$(cd /mnt/c && cmd.exe /c 'echo %LOCALAPPDATA%' 2>/dev/null | tr -d '\r')")
    WIN_PY=$(ls -d "$LOCALAPPDATA_DIR"/Programs/Python/Python3* 2>/dev/null | sort -V | tail -1 || true)
    [ -n "$WIN_PY" ] || die "Windows Python not found"
    BUILD="$LOCALAPPDATA_DIR/Temp/plieuse-site"
  else
    WIN_PY=""
    BUILD="$ROOT/.site_build"
  fi
  for PART in $PARTS; do
    case "$PART" in U) WORLD=bending_cell.wbt ;; Z) WORLD=bending_cell_Z.wbt ;; *) die "part U or Z" ;; esac
    NAME="cell_$PART"
    rm -rf "$BUILD"; mkdir -p "$BUILD/site"
    cp -r "$ROOT/controllers" "$ROOT/protos" "$ROOT/worlds" "$BUILD/"
    rm -rf "$BUILD"/controllers/mcp_*
    find "$BUILD" -name __pycache__ -prune -exec rm -rf {} +
    sed "s/basicTimeStep 8/basicTimeStep $STEP/" "$ROOT/worlds/$WORLD" > "$BUILD/worlds/.site_record.wbt"
    cat >> "$BUILD/worlds/.site_record.wbt" <<WBT
Robot {
  name "animation_recorder"
  controller "animation_recorder"
  controllerArgs [ "../../site/$NAME.html" "0" "$END" ]
  supervisor TRUE
}
WBT
    LOG="$ROOT/site/.build_$PART.log"
    if [ -n "$WIN_PY" ]; then
      printf '@echo off\r\nset "PATH=%s;%%PATH%%"\r\nset "BENDING_PART=%s"\r\n"%s" --batch --mode=fast --minimize --stdout --stderr "%%~dp0worlds\\.site_record.wbt"\r\n' \
        "$(wslpath -w "$WIN_PY")" "$PART" "$(wslpath -w "$WIN_WEBOTS")" > "$BUILD/record.bat"
      (cd "$BUILD" && timeout "${WEBOTS_TIMEOUT:-1800}" cmd.exe /c record.bat 2>&1 | tr -d '\r' > "$LOG") || true
    else
      BENDING_PART=$PART timeout "${WEBOTS_TIMEOUT:-1800}" "${WEBOTS:-webots}" --batch --mode=fast --no-rendering \
        --stdout --stderr "$BUILD/worlds/.site_record.wbt" > "$LOG" 2>&1 || true
    fi
    for f in $NAME.html $NAME.json $NAME.w3d; do
      [ -s "$BUILD/site/$f" ] || die "site/$f missing (see $LOG)"
    done
    rm -f "$ROOT"/site/$NAME.{html,css,json,w3d}
    cp "$BUILD"/site/$NAME.{html,css,json,w3d} "$ROOT/site/"
    grep -E "contact|fault|error|Error|Traceback|cycle" "$LOG" | tail -n 8 || true
  done
  rm -rf "$ROOT/.site_build"
fi

# meshes referenced by the animations: url "meshes/<name>.obj" (names are unique across protos/meshes/*/)
rm -rf "$ROOT/site/meshes"; mkdir -p "$ROOT/site/meshes"
cat "$ROOT"/site/cell_*.w3d | grep -oE '"(meshes|textures)/[A-Za-z0-9_.-]+"' | tr -d '"' | sort -u | while read -r f; do
  src=$(ls "$ROOT"/protos/meshes/*/"$(basename "$f")" 2>/dev/null | head -1)
  [ -n "$src" ] || die "$f not found in protos/meshes"
  mkdir -p "$ROOT/site/$(dirname "$f")"
  cp "$src" "$ROOT/site/$f"
done

for PART in U Z; do
  page="$ROOT/site/cell_$PART.html"
  [ -f "$page" ] || continue
  python3 - "$page" "$PART" <<'PY'
import re
import sys

p, part = sys.argv[1], sys.argv[2]
s = open(p, encoding="utf-8").read()
shape = "U channel (two 90° bends, same direction)" if part == "U" else "Z profile (two 90° bends, opposite directions)"
other = "Z" if part == "U" else "U"
desc = ("<p><strong>Robotic press-brake cell</strong> (Webots R2025a), part: <strong>" + shape + "</strong>.<br><br>"
        "A UR20 with an OnRobot VGP20 vacuum gripper picks 2 mm steel blanks from a stack, re-centres them, presents "
        "them against the backgauge of an Amada 100 t / 3 m press brake, follows the sheet during each bend and "
        "stacks the finished profiles on a Euro pallet.<br>"
        "Left click: orbit · right click: pan · mouse wheel: zoom · bottom bar: play / scrub the timeline.<br><br>"
        "Other part: <a href='cell_" + other + ".html'>" + other + " profile</a> · Source code: "
        "<a href='https://github.com/NicolasBrochen/press-brake-cell-webots'>"
        "github.com/NicolasBrochen/press-brake-cell-webots</a></p>")
s = re.sub(r'<div class="description-container">.*?</div>', '<div class="description-container">' + desc + "</div>",
           s, flags=re.S)
s = re.sub(r"<h1>.*?</h1>", "<h1>3D animation: <strong>Robotic press-brake cell, " + part + " part</strong></h1>", s,
           flags=re.S)
s = re.sub(r"<title>.*?</title>", "<title>Robotic press-brake cell, " + part + " part (Webots)</title>", s, flags=re.S)
if 'lang="en"' not in s:
    s = s.replace("<html xmlns=", '<html lang="en" xmlns=')
s = s.replace("If the animation is not loading correctly", "If the animation does not load correctly")
open(p, "w", encoding="utf-8").write(s)
PY
done

cat > "$ROOT/site/index.html" <<'HTML'
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta http-equiv="refresh" content="0; url=cell_U.html">
  <title>Robotic press-brake cell (Webots)</title>
</head>
<body>
  <p><a href="cell_U.html">U channel</a> · <a href="cell_Z.html">Z profile</a></p>
</body>
</html>
HTML
for PART in U Z; do
  [ -s "$ROOT/docs/cycle_$PART.jpg" ] && ffmpeg -loglevel error -y -i "$ROOT/docs/cycle_$PART.jpg" -vf scale=768:-1 \
    -q:v 4 "$ROOT/site/cell_$PART.jpg"
done
touch "$ROOT/site/.nojekyll"
du -sh "$ROOT/site"
