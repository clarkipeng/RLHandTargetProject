#!/bin/bash
# Exit 0 while the PI is in a game, 1 when not. A game is the foreground window of his Windows session covering the whole of the
# primary monitor (fullscreen or borderless; a maximized window stops at the taskbar) and not the shell: explorer is the desktop
# and the taskbar, LockApp the lock screen. The facts come from in_game.ps1 (user32), the decision is `decide`.
#   tools/win/in_game.sh                                                 measure now
#   tools/win/in_game.sh --line "<process l t r b ml mt mr mb primary>"  decide on a given line (the test's fixtures)
#   tools/win/in_game.sh --show                                          print the measured line and the verdict
decide() {
  local name l t r b ml mt mr mb pri
  read -r name l t r b ml mt mr mb pri <<< "$1"
  [[ -n "$pri" ]] || return 1                         # no foreground window, or a line we cannot read
  [[ "$pri" == 1 ]] || return 1                       # only the primary monitor
  case "${name,,}" in explorer|lockapp|searchhost|startmenuexperiencehost|shellexperiencehost) return 1 ;; esac
  (( l <= ml && t <= mt && r >= mr && b >= mb ))
}
measure() { /mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe -NoProfile -NonInteractive -ExecutionPolicy Bypass \
  -File "$(wslpath -w "$(dirname "$(readlink -f "$0")")/in_game.ps1")" | tr -d '\r'; }
case "${1:-}" in
  --line) decide "$2"; exit ;;
  --show) line="$(measure)"; echo "$line"; decide "$line" && echo "in game" || echo "not in game"; exit 0 ;;
  "") decide "$(measure)" ;;
  *) echo "usage: in_game.sh [--line \"<process l t r b ml mt mr mb primary>\" | --show]" >&2; exit 2 ;;
esac
