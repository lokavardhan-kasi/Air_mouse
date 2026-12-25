#!/usr/bin/env bash
# One-time setup for the Saranyu drone simulation in this folder:
#   1. adds the command `simdrone` to ~/.bashrc (one line, marked "# saranyu-simdrone")
#   2. checks that ROS 2 Jazzy + Gazebo Harmonic packages are installed (prints the apt
#      command if not) and builds the simulation package here.
# Run (from wherever this folder is):  bash install_simdrone.sh && source ~/.bashrc
# Undo: delete the line ending in "# saranyu-simdrone" from ~/.bashrc.

SIM_HOME="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
BASHRC="$HOME/.bashrc"
LINE="alias simdrone='bash \"$SIM_HOME/simdrone\"'  # saranyu-simdrone"

touch "$BASHRC"
if grep -q "# saranyu-simdrone" "$BASHRC"; then
  tmp="$(mktemp)"
  grep -v "# saranyu-simdrone" "$BASHRC" > "$tmp" && cat "$tmp" > "$BASHRC"
  rm -f "$tmp"
fi
printf '%s\n' "$LINE" >> "$BASHRC"
echo "[simdrone] Command added to $BASHRC:"
echo "           $LINE"

bash "$SIM_HOME/simdrone" --build || { echo "[simdrone] Setup stopped: fix the message above, then run this script again."; exit 1; }

echo
echo "[simdrone] Ready. In this terminal run:  source ~/.bashrc"
echo "           (new terminals have it already), then type:  simdrone"
