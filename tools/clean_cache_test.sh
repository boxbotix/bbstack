#!/usr/bin/env bash
# Exercises clean_cache.sh on a throwaway repository: one case per keep rule.
set -euo pipefail
src="$(cd "$(dirname "$0")" && pwd)/clean_cache.sh"
tmp="$(mktemp -d)"
tmp="$(cd "$tmp" && pwd -P)"
pid=""
trap '[ -z "$pid" ] || kill "$pid" 2>/dev/null || true; rm -rf "$tmp"' EXIT
fail() { echo "FAIL: $*" >&2; exit 1; }

repo="$tmp/my repo"
mkdir -p "$repo/tools" "$repo/src"
cp "$src" "$repo/tools/"
printf '[package]\nname = "x"\nversion = "0.0.0"\nedition = "2021"\n' >"$repo/Cargo.toml"
echo 'pub fn x() {}' >"$repo/src/lib.rs"
git -C "$repo" init -q
git -C "$repo" add .
git -C "$repo" -c user.name=t -c user.email=t@t -c commit.gpgsign=false commit -qm init
for w in idle fresh untagged linked tracked busy; do
  git -C "$repo" worktree add -q --detach "$tmp/$w"
  mkdir -p "$tmp/$w/target/debug"
  echo 'Signature: 8a477f597d28d172789f06886806bc55' >"$tmp/$w/target/CACHEDIR.TAG"
  echo artifact >"$tmp/$w/target/debug/out"
done
rm "$tmp/untagged/target/CACHEDIR.TAG"
mv "$tmp/linked/target" "$tmp/outside" && ln -s "$tmp/outside" "$tmp/linked/target"
git -C "$tmp/tracked" add -f target/debug/out
find "$tmp"/*/target "$tmp/outside" -exec touch -h -t 202001010000 {} +
touch "$tmp/fresh/target/debug/out"
tail -f "$tmp/busy/target/debug/out" >/dev/null &
pid=$!
sleep 1

run() { "$repo/tools/clean_cache.sh" "$@"; }
out="$(run)"
grep -q "would .*$tmp/idle/target" <<<"$out" || fail "dry run did not offer idle: $out"
[ "$(grep -c '^would' <<<"$out")" = 1 ] || fail "dry run offered a protected directory: $out"
[ -f "$tmp/idle/target/debug/out" ] || fail "dry run deleted files"

out="$(run --yes)"
[ ! -e "$tmp/idle/target/debug/out" ] || fail "--yes did not clean idle: $out"
for w in fresh untagged linked tracked busy; do
  [ -f "$tmp/$w/target/debug/out" ] || fail "--yes deleted $w"
done
for why in "used in last" "no CACHEDIR.TAG" "symlinked path" "has tracked files" "open in a process"; do
  grep -q "$why" <<<"$out" || fail "no directory was kept for: $why"
done
[ -f "$tmp/idle/src/lib.rs" ] || fail "source was deleted"
for bad in 0 -5 x ''; do ! run --yes --idle-min "$bad" >/dev/null 2>&1 || fail "accepted --idle-min '$bad'"; done
echo "clean_cache_test: ok"
