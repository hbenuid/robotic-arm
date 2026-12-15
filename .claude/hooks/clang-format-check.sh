#!/usr/bin/env bash
# Claude Code PostToolUse hook (Edit|Write, .claude/settings.json), beside ruff-check.sh and ty-check.sh: clang-format's
# check on the C++ file Claude just wrote under software/, in ROS 2's style (software/ros/.clang-format) with the
# clang-format of software/'s ros environment; any other file is skipped. A file not in that style goes back to Claude
# (exit 2) - `pixi run format` in software/ rewrites it. Tooling trouble (no pixi, the ros environment not installed
# here, a clang-format config error) never blocks an edit: that exits 0. macOS bash 3.2.
set -u

input="$(cat)"
if command -v jq >/dev/null 2>&1; then
  file="$(printf '%s' "$input" | jq -r '.tool_input.file_path // empty' 2>/dev/null)"
else
  file="$(printf '%s' "$input" | python3 -c 'import json, sys; print(json.load(sys.stdin).get("tool_input", {}).get("file_path", ""))' 2>/dev/null)"
fi
case "${file:-}" in *.cpp | *.cc | *.hpp | *.h) ;; *) exit 0 ;; esac
[ -f "$file" ] || exit 0

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
case "$file" in
  "$repo"/software/*) project="$repo/software" ;;
  *)                  exit 0 ;;   # not software/'s, or not in this repo
esac
command -v pixi >/dev/null 2>&1 || exit 0
[ -d "$project/.pixi/envs/ros" ] || exit 0   # clang-format is the ros environment's: never installed from here

out="$(cd "$project" && pixi run --frozen --quiet -e ros clang-format --dry-run --Werror "$file" 2>&1)"
rc=$?
if [ $rc -ne 0 ]; then
  case "$out" in
    *clang-format-violations*)
      printf 'clang-format %s (ROS 2 style; `pixi run format` in software/ fixes it):\n%s\n' \
        "${file#"$repo"/}" "$out" >&2
      exit 2 ;;
  esac
fi
exit 0
