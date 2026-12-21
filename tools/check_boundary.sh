#!/bin/sh
# Ratchet for the crate boundary: lines naming a board, pin or STM32 peripheral in the
# pure no_std crates may fall but never rise. Existing offenders are tracked in #44 and #52.
# After removing some, lower the baseline with: tools/check_boundary.sh --update
set -eu
PATTERN='[Ss][Tt][Mm]32|(USART|UART|SPI|TIM|FDCAN|I2C)[0-9]+|\bP[A-K][0-9]{1,2}\b|FLASH_SR|CFSR|\bARK\b|[Aa]rk[-_ ]?([Ff][Pp][Vv]|[Hh]7)|[Ll]ucid|\b[Bb]sp[-_]|Pc[0-9]'
DIRS='crates/bbcore/src crates/bbcrsf/src crates/bbwire/src crates/bbdxl/src'
BASELINE=tools/boundary-baseline.txt

# grep exits 1 for "no matching line" and 2 or more for a read error; only the first is a result.
status=0
# shellcheck disable=SC2086
raw=$(grep -rcE "$PATTERN" $DIRS) || status=$?
if [ "$status" -gt 1 ]; then
    echo "boundary: scan failed (grep exit $status); baseline left unchanged" >&2
    exit 2
fi
actual=$(printf '%s\n' "$raw" | grep -v ':0$' | sort || true)

if [ "${1:-}" = "--update" ]; then
    printf '%s\n' "$actual" > "$BASELINE"
    exit 0
fi
# The baseline is read in BEGIN, not as a second input file: an empty baseline would
# otherwise make awk treat every scanned line as baseline.
printf '%s\n' "$actual" | awk -F: -v baseline="$BASELINE" '
    BEGIN { while ((getline line < baseline) > 0) { split(line, f, ":"); base[f[1]] = f[2] } }
    $2 > base[$1] + 0 {
        printf "boundary: %s has %d lines naming a board, pin or peripheral; baseline is %d\n", $1, $2, base[$1]
        bad = 1
    }
    END { exit bad }'
