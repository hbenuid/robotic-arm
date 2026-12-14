#!/usr/bin/env bash
# Claude Code PostToolUse hook (Edit|Write, .claude/settings.json), beside ruff-check.sh: `ty check` on the .py file
# Claude just wrote, with the ty and the rules of its project - cad/ (uv, [tool.ty] in its pyproject.toml) or software/
# (pixi, software/ty.toml); any other .py is skipped. Only that file: a whole-project check would flag the other files
# of a change half made - the git pre-commit hook checks the whole project. Findings go back to Claude (exit 2).
# Tooling trouble (no uv or pixi, an environment that does not install, a ty config error) never blocks an edit: that
# exits 0. macOS bash 3.2.
set -u

input="$(cat)"
if command -v jq >/dev/null 2>&1; then
  file="$(printf '%s' "$input" | jq -r '.tool_input.file_path // empty' 2>/dev/null)"
else
  file="$(printf '%s' "$input" | python3 -c 'import json, sys; print(json.load(sys.stdin).get("tool_input", {}).get("file_path", ""))' 2>/dev/null)"
fi
case "${file:-}" in *.py) ;; *) exit 0 ;; esac
[ -f "$file" ] || exit 0

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
case "$file" in
  "$repo"/cad/*)      project="$repo/cad";      runner=uv ;;
  "$repo"/software/*) project="$repo/software"; runner=pixi ;;
  *)                  exit 0 ;;   # in neither project, or not in this repo
esac
command -v "$runner" >/dev/null 2>&1 || exit 0

if [ "$runner" = uv ]; then
  out="$(cd "$project" && uv run --frozen --quiet ty check --force-exclude --output-format concise "$file" 2>&1)"
  rc=$?
else
  # The ROS code type-checks only where ROS is: software/ros/ in the ros environment - skipped (tooling trouble) on a
  # machine that has not installed it, never installed from here. The rest of software/ in the light default one.
  env=default
  case "$file" in "$repo"/software/ros/*) env=ros ;; esac
  [ "$env" = default ] || [ -d "$project/.pixi/envs/ros" ] || exit 0
  # pixi's own errors exit 1 too, like a finding: an environment that will not install is tooling trouble
  (cd "$project" && pixi install --frozen --quiet -e "$env" >/dev/null 2>&1) || exit 0
  out="$(cd "$project" && pixi run --frozen --quiet -e "$env" ty check --force-exclude --output-format concise "$file" 2>&1)"
  rc=$?
fi
if [ $rc -eq 1 ]; then   # 1 = findings (a warning too: error-on-warning in the rules); 0 = clean; else ty failed
  printf 'ty check %s:\n%s\n' "${file#"$repo"/}" "$out" >&2
  exit 2
fi
exit 0
