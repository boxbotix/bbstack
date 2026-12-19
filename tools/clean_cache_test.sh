#!/usr/bin/env bash
# Exercises clean_cache.sh on a throwaway repository: one case per keep rule.
set -euo pipefail
src="$(cd "$(dirname "$0")" && pwd)/clean_cache.sh"
tmp="$(mktemp -d)"
tmp="$(cd "$tmp" && pwd -P)"
pid=""
trap '[ -z "$pid" ] || kill "$pid" 2>/dev/null || true; rm -rf "$tmp"' EXIT
fail() { echo "FAIL: $*" >&2; exit 1; }
unset CARGO_BUILD_BUILD_DIR CARGO_TARGET_DIR
# An inherited GIT_INDEX_FILE would make the corrupt-index case truncate it.
unset ${!GIT_@}

repo="$tmp/my repo"
new_repo() {
  mkdir -p "$1/src" "$1/firmware/bbpilot/src"
  printf '[package]\nname = "x"\nversion = "0.0.0"\nedition = "2021"\n[workspace]\n' | tee "$1/Cargo.toml" >"$1/firmware/bbpilot/Cargo.toml"
  echo 'pub fn x() {}' | tee "$1/src/lib.rs" >"$1/firmware/bbpilot/src/lib.rs"
  git -C "$1" init -q
  git -C "$1" add .
  git -C "$1" -c user.name=t -c user.email=t@t -c commit.gpgsign=false commit -qm init
}
output() { # a build output directory holding one artifact
  mkdir -p "$1/debug"
  echo 'Signature: 8a477f597d28d172789f06886806bc55' >"$1/CACHEDIR.TAG"
  echo artifact >"$1/debug/out"
}
new_repo "$repo"
mkdir "$repo/tools" && cp "$src" "$repo/tools/"

for w in idle fresh untagged linked tracked cased badindex busy moved "{workspace-path-hash}"; do
  git -C "$repo" worktree add -q --detach "$tmp/$w"
  output "$tmp/$w/target"
done
output "$tmp/idle/firmware/bbpilot/target"
rm "$tmp/untagged/target/CACHEDIR.TAG"
mv "$tmp/linked/target" "$tmp/outside" && ln -s "$tmp/outside" "$tmp/linked/target"
output "$tmp/tracked/firmware/bbpilot/target"
git -C "$tmp/tracked" add -f target/debug/out firmware/bbpilot/target/debug/out
blob="$(git -C "$tmp/cased" hash-object -w src/lib.rs)"
git -C "$tmp/cased" update-index --add --cacheinfo "100644,$blob,Target/data"
index="$(git -C "$tmp/badindex" rev-parse --path-format=absolute --git-path index)"
case "$index" in "$repo/.git/"*) printf 'DIRC' >"$index" ;; *) fail "index outside the fixture: $index" ;; esac
# Another repository behind a symlink at a moved worktree's old path.
new_repo "$tmp/other" && output "$tmp/other/target"
mv "$tmp/moved" "$tmp/moved-away" && ln -s "$tmp/other" "$tmp/moved"
# Another repository at the first line of a worktree path containing a newline.
new_repo "$tmp/with" && output "$tmp/with/target"
git -C "$repo" worktree add -q --detach "$tmp/with
newline"
output "$tmp/with
newline/target"
# The directories Cargo would really use for a worktree named like a template.
output "$tmp/{workspace-path-hash}/firmware/bbpilot/target"
expanded=()
for rel in target firmware/bbpilot/target; do
  dir="$tmp/{workspace-path-hash}/$rel"
  real="$(CARGO_BUILD_BUILD_DIR="$dir" cargo metadata --offline --no-deps --format-version 1 --manifest-path "${dir%/target}/Cargo.toml" | sed -n 's/.*"build_directory":"\([^"]*\)".*/\1/p')"
  case "$real" in "$dir") fail "this cargo does not expand templates" ;; "$tmp"/*) output "$real"; expanded+=("$real") ;; *) fail "unexpected build directory: $real" ;; esac
done
# A build directory configured outside every worktree.
output "$tmp/builddir"
mkdir -p "$tmp/cwd/.cargo" && printf '[build]\nbuild-dir = "%s"\n' "$tmp/builddir" >"$tmp/cwd/.cargo/config.toml"

find "$tmp" \( -path '*/target*' -o -path "$tmp/outside*" -o -path "$tmp/builddir*" \) -exec touch -h -t 202001010000 {} +
touch "$tmp/fresh/target/debug/out"
tail -f "$tmp/busy/target/debug/out" >/dev/null &
pid=$!
sleep 1

run() { (cd "$tmp/cwd" && "$repo/tools/clean_cache.sh" "$@"); }
protected() {
  local f
  for f in fresh/target untagged/target outside tracked/target tracked/firmware/bbpilot/target "{workspace-path-hash}/target" "{workspace-path-hash}/firmware/bbpilot/target" cased/target badindex/target busy/target other/target with/target builddir; do
    [ -f "$tmp/$f/debug/out" ] || fail "$1 deleted $f"
  done
  for f in "${expanded[@]}"; do [ -f "$f/debug/out" ] || fail "$1 deleted $f"; done
}

out="$(run)"
[ "$(grep '^would' <<<"$out" | sed 's/^would *[0-9]* MB  //')" = "$tmp/idle/target
$tmp/idle/firmware/bbpilot/target
$tmp/with" ] || fail "dry run plan is wrong: $out"
grep -q '^Dry run: 3 MB' <<<"$out" || fail "wrong total: $out"
[ -f "$tmp/idle/target/debug/out" ] || fail "dry run deleted files"
[ "$(GIT_LITERAL_PATHSPECS=1 run)" = "$out" ] || fail "GIT_LITERAL_PATHSPECS changed the plan"
for why in "used in last" "no CACHEDIR.TAG" "symlinked path" "braces in path" "git check failed" "open in a process" "not a checkout"; do
  grep -q "$why" <<<"$out" || fail "nothing was kept for: $why"
done
[ "$(grep -c 'has tracked files' <<<"$out")" = 3 ] || fail "tracked files missed: $out"

# An lsof that cannot do its check must keep everything.
mkdir "$tmp/bin"
for code in "1; a diagnostic" "2; silent"; do
  printf '#!/bin/sh\n[ %s = 2 ] || echo broken >&2\nexit %s\n' "${code%%;*}" "${code%%;*}" >"$tmp/bin/lsof" && chmod +x "$tmp/bin/lsof"
  out="$(PATH="$tmp/bin:$PATH" run)"
  grep -q "lsof check failed" <<<"$out" && ! grep -q '^would' <<<"$out" || fail "lsof failure $code was ignored"
done

for bad in 0 -5 x '' 100000 9223372036854775807; do ! run --idle-min "$bad" >/dev/null 2>&1 || fail "accepted --idle-min '$bad'"; done
out="$(run --idle-min 99999)"
grep -q "fresh/target (used in last 99999m)" <<<"$out" || fail "upper bound lost the fresh file"
touch -t "$(date -v-10M +%Y%m%d%H%M 2>/dev/null || date -d '10 minutes ago' +%Y%m%d%H%M)" "$tmp/idle/target/debug/out"
out="$(run --idle-min 30)"
grep -q "idle/target (used in last 30m)" <<<"$out" || fail "--idle-min 30 ignored a 10 minute old file"
out="$(run --idle-min 5)"
grep -q "would .*$tmp/idle/target" <<<"$out" || fail "--idle-min 5 kept a 10 minute old file"

# Build directory set by config for the first clean, by environment for the second.
out="$(GIT_LITERAL_PATHSPECS=1 run --yes --idle-min 5)"
grep -q '^Cleaned 3 MB' <<<"$out" || fail "wrong total: $out"
[ ! -e "$tmp/with
newline/target/debug/out" ] || fail "--yes did not clean the newline worktree"
[ ! -e "$tmp/idle/target/debug/out" ] || fail "--yes did not clean idle/target"
[ ! -e "$tmp/idle/firmware/bbpilot/target/debug/out" ] || fail "--yes did not clean the firmware target"
protected "--yes"
output "$tmp/idle/target"
find "$tmp/idle/target" -exec touch -t 202001010000 {} +
CARGO_BUILD_BUILD_DIR="$tmp/builddir" run --yes >/dev/null
[ ! -e "$tmp/idle/target/debug/out" ] || fail "second --yes did not clean idle/target"
protected "--yes with CARGO_BUILD_BUILD_DIR"
[ -f "$tmp/idle/src/lib.rs" ] || fail "source was deleted"
echo "clean_cache_test: ok"
