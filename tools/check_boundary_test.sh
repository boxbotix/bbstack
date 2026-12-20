#!/bin/sh
# Regression cases for check_boundary.sh, run in a scratch tree so the repository is untouched.
set -eu
script=$(cd "$(dirname "$0")" && pwd)/check_boundary.sh
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
fail() { echo "check_boundary_test: $1" >&2; exit 1; }

fresh() {
    rm -rf "$tmp/crates" "$tmp/tools"
    mkdir -p "$tmp/crates/bbcore/src" "$tmp/crates/bbcrsf/src" "$tmp/crates/bbwire/src" "$tmp/crates/bbdxl/src" "$tmp/tools"
    echo 'let tilt = roll.cos() * pitch.cos();' > "$tmp/crates/bbcore/src/math.rs"
    : > "$tmp/tools/boundary-baseline.txt"
}
run() { (cd "$tmp" && "$script" "$@") >/dev/null 2>&1; }

fresh
run || fail "plain math must pass"

for line in '// Lucid H7 (bsp-lucid-h7)' '// embassy_stm32::gpio' 'const X: u8 = UART7;' '// ARK FPV wiring' '// drive PC6'; do
    fresh
    echo "$line" > "$tmp/crates/bbwire/src/new.rs"
    if run; then fail "must reject: $line"; fi
done

# bbdxl is also covered by the pure no_std crate boundary ratchet.
fresh
echo '// USART1 PB6' > "$tmp/crates/bbdxl/src/new.rs"
if run; then fail "must reject board/pin strings in bbdxl"; fi

# A line already counted in the baseline passes; one more in the same file fails.
fresh
echo '// SPI1' > "$tmp/crates/bbcore/src/imu.rs"
run --update
run || fail "baselined line must pass"
echo '// SPI1 again' >> "$tmp/crates/bbcore/src/imu.rs"
if run; then fail "growth past the baseline must fail"; fi

# A scan error is a failure and never rewrites the baseline.
fresh
echo 'crates/bbcore/src/imu.rs:1' > "$tmp/tools/boundary-baseline.txt"
rm -rf "$tmp/crates/bbwire/src"
if run; then fail "missing scan directory must fail"; fi
if run --update; then fail "--update on a scan error must fail"; fi
[ "$(cat "$tmp/tools/boundary-baseline.txt")" = 'crates/bbcore/src/imu.rs:1' ] || fail "baseline changed on a scan error"

echo "check_boundary_test: ok"
