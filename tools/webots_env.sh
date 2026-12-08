# Selects the Webots used by the build scripts (to be "sourced").
#
# Under WSL, if Webots is installed on the Windows side with a Windows Python, it is used: rendering goes straight to
# the GPU, without the WSLg/D3D12 layer (2 to 3 times faster). The project is then copied into a Windows folder
# (%LOCALAPPDATA%\Temp\tournage-build), more reliable than a \\wsl.localhost path.
#   WEBOTS_MODE=linux|windows   force a mode (default: windows if available, otherwise linux)
#   WEBOTS=...                  Linux Webots executable (linux mode)
#
# Provides: RUN_ROOT (project root as seen by Webots), prepare_run_root, run_webots <world> <args...>,
#           winpath <path> (path as Webots must read it)
#
# Copied from the turning-cell project and not used here (see tools/run_windows.sh).

WIN_WEBOTS="/mnt/c/Program Files/Webots/msys64/mingw64/bin/webots.exe"

_detect_mode() {
  if [ -n "${WEBOTS_MODE:-}" ]; then echo "$WEBOTS_MODE"; return; fi
  if grep -qi microsoft /proc/version 2>/dev/null && [ -x "$WIN_WEBOTS" ] && command -v cmd.exe >/dev/null; then
    echo windows
  else
    echo linux
  fi
}
MODE=$(_detect_mode)

if [ "$MODE" = windows ]; then
  LOCALAPPDATA_WIN=$(cd /mnt/c && cmd.exe /c 'echo %LOCALAPPDATA%' 2>/dev/null | tr -d '\r')
  RUN_ROOT="$(wslpath -u "$LOCALAPPDATA_WIN")/Temp/tournage-build"
  WIN_PY=$(ls -d "$(wslpath -u "$LOCALAPPDATA_WIN")"/Programs/Python/Python3* 2>/dev/null | sort -V | tail -1)
  [ -n "$WIN_PY" ] || { echo "✗ Windows Python not found (winget install -e --id Python.Python.3.12)"; exit 1; }
else
  RUN_ROOT="$ROOT"
fi
echo "Webots: $MODE mode (project read from $RUN_ROOT)"

prepare_run_root() {
  [ "$MODE" = windows ] || return 0
  rm -rf "$RUN_ROOT"
  mkdir -p "$RUN_ROOT/site" "$RUN_ROOT/worlds"
  cp -r "$ROOT/controllers" "$ROOT/protos" "$RUN_ROOT/"
  cp "$ROOT/worlds/tournage.wbt" "$RUN_ROOT/worlds/"
  rm -rf "$RUN_ROOT"/controllers/mcp_*
  find "$RUN_ROOT" -name __pycache__ -prune -exec rm -rf {} +
  printf '@echo off\r\nset "PATH=%s;%%PATH%%"\r\n"%s" %%*\r\n' "$(wslpath -w "$WIN_PY")" "$(wslpath -w "$WIN_WEBOTS")" \
    > "$RUN_ROOT/webots_run.bat"
}

winpath() {
  if [ "$MODE" = windows ]; then wslpath -m "$1"; else echo "$1"; fi
}

run_webots() {  # run_webots <world (Linux path)> [Webots options...]   (limit: WEBOTS_TIMEOUT, 1800 s)
  local world=$1; shift
  if [ "$MODE" = windows ]; then
    (cd /mnt/c && timeout "${WEBOTS_TIMEOUT:-1800}" cmd.exe /c \
      "$(wslpath -w "$RUN_ROOT/webots_run.bat") $* $(wslpath -w "$world")") | tr -d '\r'
  else
    timeout "${WEBOTS_TIMEOUT:-1800}" "${WEBOTS:-webots}" "$@" "$world"
  fi
}
