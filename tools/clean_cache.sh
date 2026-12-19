#!/usr/bin/env bash
# Reclaim disk from idle Cargo build output in every worktree of this repository.
# Prints a plan by default; deletes only with --yes, and only through `cargo clean`.
# Usage: tools/clean_cache.sh [--yes] [--idle-min N]   (N: 1-99999 minutes, default 60)
set -euo pipefail
# Inherited Git settings (set inside hooks, for example) can point every `git -C`
# below at one repository, or turn the pathspec in keep_reason into plain text.
unset ${!GIT_@}

yes=0
idle=60
while [ $# -gt 0 ]; do
  case "$1" in
    --yes) yes=1 ;;
    --idle-min) shift; idle="${1:-}" ;;
    *) sed -n '2,4s/^# //p' "$0"; exit 2 ;;
  esac
  shift
done
# find(1) silently matches nothing when the number overflows, so bound it.
case "$idle" in '' | 0* | *[!0-9]* | ??????*) echo "--idle-min needs a whole number from 1 to 99999" >&2; exit 2 ;; esac
for tool in cargo git lsof; do
  command -v "$tool" >/dev/null || { echo "$tool is required" >&2; exit 1; }
done

common_dir() { git -C "$1" rev-parse --path-format=absolute --git-common-dir; }
repo="$(common_dir "$(dirname "$0")")"

# True when the registered path still holds that checkout of this repository,
# not a symlink or another repository left where a moved worktree used to be.
is_our_worktree() {
  local top common
  [ "$(cd "$1" 2>/dev/null && pwd -P)" = "$1" ] || return 1
  top="$(git -C "$1" rev-parse --show-toplevel 2>/dev/null)" || return 1
  common="$(common_dir "$1" 2>/dev/null)" || return 1
  [ "$top" = "$1" ] && [ "$common" = "$repo" ]
}

# Prints why a target directory must be kept, or nothing when it may be cleaned.
# A check that cannot run keeps the directory.
keep_reason() {
  local wt="$1" rel="$2" dir="$1/$2" found status=0
  # A symlink could lead the delete outside this worktree.
  if [ "$(cd "$dir" && pwd -P)" != "$dir" ]; then echo "symlinked path"; return; fi
  # Cargo expands {templates} in its build directory, so it would delete elsewhere.
  case "$dir" in *[{}]*) echo "braces in path"; return ;; esac
  # Cargo writes this tag; without it the directory may not be build output.
  if [ ! -f "$dir/CACHEDIR.TAG" ]; then echo "no CACHEDIR.TAG"; return; fi
  # icase: on a case-insensitive volume a tracked Target/ is this directory.
  found="$(git -C "$wt" ls-files -- ":(icase)$rel" 2>/dev/null)" || { echo "git check failed"; return; }
  if [ -n "$found" ]; then echo "has tracked files"; return; fi
  # An agent between two builds has no process to detect, only recent files.
  found="$(find "$dir" -mmin "-$idle" -print 2>/dev/null)" || { echo "cannot read it all"; return; }
  if [ -n "$found" ]; then echo "used in last ${idle}m"; return; fi
  # A long soak run executes a binary from here without writing to it.
  # lsof exits 1 both for "nothing open" and for a match, so read its output:
  # only process ids mean open, and anything else is a diagnostic.
  found="$(lsof -t +D "$dir" 2>&1)" || status=$?
  if [ "$status" -gt 1 ]; then echo "lsof check failed"; return; fi
  case "$found" in
    '') ;;
    *[!0-9$'\n']*) echo "lsof check failed" ;;
    *) echo "open in a process" ;;
  esac
}

total=0
visit() {
  local wt="$1" rel dir reason mb
  for rel in target firmware/bbpilot/target; do
    dir="$wt/$rel"
    [ -d "$dir" ] || continue
    reason="$(keep_reason "$wt" "$rel")"
    mb="$(cd "$dir" && du -sm . | cut -f1)"
    if [ -n "$reason" ]; then
      printf 'keep   %6s MB  %s (%s)\n' "$mb" "$dir" "$reason"
      continue
    fi
    if [ "$yes" = 1 ]; then
      # Without the variable, a configured build.build-dir is deleted as well.
      CARGO_BUILD_BUILD_DIR="$dir" cargo clean --quiet --offline \
        --manifest-path "${dir%/target}/Cargo.toml" --target-dir "$dir" </dev/null
      printf 'clean  %6s MB  %s\n' "$mb" "$dir"
    else
      printf 'would  %6s MB  %s\n' "$mb" "$dir"
    fi
    total=$((total + mb))
  done
}

# A file, not a pipe: NUL-separated paths survive and a git failure stops the run.
list="$(mktemp)"
trap 'rm -f "$list"' EXIT
git -C "$(dirname "$0")" worktree list --porcelain -z >"$list"
while IFS= read -r -d '' field; do
  case "$field" in
    "worktree "*)
      wt="${field#worktree }"
      if is_our_worktree "$wt"; then visit "$wt"; else printf 'skip              %s (not a checkout of this repository)\n' "$wt"; fi
      ;;
  esac
done <"$list"

if [ "$yes" = 1 ]; then echo "Cleaned ${total} MB."; else echo "Dry run: ${total} MB can be cleaned. Run again with --yes."; fi
