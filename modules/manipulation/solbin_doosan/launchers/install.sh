#!/usr/bin/env bash
set -e
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
desktop="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"
mkdir -p "$desktop"
create() {
  local name="$1" script="$2"
  local file="$desktop/$name.desktop"
  cat > "$file" <<ENTRY
[Desktop Entry]
Type=Application
Name=$name
Exec=/bin/bash "$root/scripts/$script"
Icon=applications-engineering
Terminal=false
Categories=Science;
ENTRY
  chmod +x "$file"
  gio set "$file" metadata::trusted true 2>/dev/null || true
}
create "E0509 Robot Control" start.sh
create "E0509 + ROBOTIS RViz" visualize.sh
