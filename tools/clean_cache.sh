#!/usr/bin/env bash
# Reclaim disk from idle Cargo build output in every worktree of this repository.
# Prints a plan by default; deletes only with --yes, and only through `cargo clean`.
# Usage: tools/clean_cache.sh [--yes] [--idle-min N]   (default: idle for 60 minutes)
set -euo pipefail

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
case "$idle" in '' | 0* | *[!0-9]*) echo "--idle-min needs a positive whole number" >&2; exit 2 ;; esac
for tool in cargo git lsof; do
  command -v "$tool" >/dev/null || { echo "$tool is required" >&2; exit 1; }
done

# Prints why a target directory must be kept, or nothing when it may be cleaned.
keep_reason() {
  local wt="$1" rel="$2" dir="$1/$2" recent
  # A symlink could lead the delete outside this worktree.
  if [ "$(cd "$dir" && pwd -P)" != "$(cd "$wt" && pwd -P)/$rel" ]; then echo "symlinked path"; return; fi
  # Cargo writes this tag; without it the directory may not be build output.
  if [ ! -f "$dir/CACHEDIR.TAG" ]; then echo "no CACHEDIR.TAG"; return; fi
  if [ -n "$(git -C "$wt" ls-files -- "$rel")" ]; then echo "has tracked files"; return; fi
  # An agent between two builds has no process to detect, only recent files.
  recent="$(find "$dir" -mmin "-$idle" -print 2>/dev/null)" || { echo "cannot read it all"; return; }
  if [ -n "$recent" ]; then echo "used in last ${idle}m"; return; fi
  # A long soak run executes a binary from here without writing to it.
  if [ -n "$(lsof -t +D "$dir" 2>/dev/null || true)" ]; then echo "open in a process"; return; fi
}

total=0
worktrees="$(git -C "$(dirname "$0")" worktree list --porcelain | sed -n 's/^worktree //p')"
while IFS= read -r wt; do
  for rel in target firmware/bbpilot/target; do
    dir="$wt/$rel"
    [ -d "$dir" ] || continue
    reason="$(keep_reason "$wt" "$rel")"
    mb="$(du -sm "$dir" | cut -f1)"
    if [ -n "$reason" ]; then
      printf 'keep   %6s MB  %s (%s)\n' "$mb" "$dir" "$reason"
      continue
    fi
    if [ "$yes" = 1 ]; then
      cargo clean --quiet --offline --manifest-path "${dir%/target}/Cargo.toml" --target-dir "$dir" </dev/null
      printf 'clean  %6s MB  %s\n' "$mb" "$dir"
    else
      printf 'would  %6s MB  %s\n' "$mb" "$dir"
    fi
    total=$((total + mb))
  done
done <<<"$worktrees"

if [ "$yes" = 1 ]; then echo "Cleaned ${total} MB."; else echo "Dry run: ${total} MB can be cleaned. Run again with --yes."; fi
