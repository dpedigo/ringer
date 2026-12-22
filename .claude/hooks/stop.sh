#!/usr/bin/env bash
# Stop hook: format, then lint and test, the bridge (Rust), the Python tools
# and the shell scripts. Formatting runs here rather than after each edit so
# files don't change under Claude mid-turn. On findings, block the stop and
# hand them back to be fixed. Skips when already re-running after a block
# (stop_hook_active), so a finding that can't be fixed can't loop.
set -uo pipefail
[ "$(jq -r '.stop_hook_active // false')" = true ] && exit 0
cd "${CLAUDE_PROJECT_DIR:-$(dirname "$0")/../..}" || exit 0

# Pinned: a newer ruff or shellcheck brings new checks, which would block
# every stop. Both come from uvx; offline with nothing cached, that half is
# skipped rather than blocking.
ruff() { uvx --quiet ruff@0.17.7 "$@"; }
shellcheck() { uvx --quiet --from shellcheck-py@0.11.0.1 shellcheck "$@"; }

# Tracked files still on disk (a deletion not yet committed is still listed),
# sorted into Python, shell (*.sh, or a sh/bash shebang) and Python test dirs.
py=() sh=() tests=()
while IFS= read -r f; do
  [ -f "$f" ] || continue
  case "$f" in
    *.py) py+=("$f"); [[ $f == */test_*.py ]] && tests+=("$(dirname "$f")") ;;
    *.sh) sh+=("$f") ;;
    *) IFS= read -r line < "$f" &&
         [[ $line =~ ^#!.*[[:space:]/](ba)?sh([[:space:]]|$) ]] && sh+=("$f") ;;
  esac
done < <(git ls-files)
mapfile -t tests < <(printf '%s\n' "${tests[@]}" | sort -u | grep .)

# check <label> <command...>: on failure, add the label and the output's tail
# to the findings.
found=""
check() {
  local label=$1 out
  shift
  out=$("$@" 2>&1) && return
  found+="$label:
$(tail -c 6000 <<<"$out")
"
}

cargo fmt --manifest-path bridge/Cargo.toml >/dev/null 2>&1
check "cargo clippy (bridge/)" \
  cargo clippy --manifest-path bridge/Cargo.toml --all-targets --quiet -- -D warnings
if [ ${#py[@]} -gt 0 ] && ruff --version >/dev/null 2>&1; then
  ruff format --quiet "${py[@]}" >/dev/null 2>&1
  check "ruff check (Python)" ruff check --quiet --output-format concise "${py[@]}"
fi
for d in "${tests[@]}"; do
  check "Python tests ($d)" python3 -m unittest discover -s "$d" -p 'test_*.py'
done
if [ ${#sh[@]} -gt 0 ] && shellcheck --version >/dev/null 2>&1; then
  check "shellcheck (shell)" shellcheck --format=gcc "${sh[@]}"
fi

[ -z "$found" ] && exit 0
jq -n --arg r "Fix these before stopping:
$found" '{decision: "block", reason: $r}'
