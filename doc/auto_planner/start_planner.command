#!/bin/bash
# Double-click to start the BioBuzz Autonomous Planner. Close this window (or press Ctrl+C) to stop it.
cd "$(dirname "$0")" || exit 1
if ! command -v node >/dev/null 2>&1; then
  echo "Node.js is needed: install it from https://nodejs.org, then double-click this again."
  read -r -p "Press Enter to close."
  exit 1
fi
(sleep 1; open "http://127.0.0.1:8765") &
node serve.js
