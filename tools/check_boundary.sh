#!/bin/sh
# Ratchet for the crate boundary: lines naming a board, pin or STM32 peripheral in the
# pure no_std crates may fall but never rise. Existing offenders are tracked in #44 and #52.
# After removing some, lower the baseline with: tools/check_boundary.sh --update
set -eu
PATTERN='STM32|(USART|UART|SPI|TIM|FDCAN|I2C)[0-9]+|\bP[A-K][0-9]{1,2}\b|FLASH_SR|CFSR|\bARK\b|ark_fpv|Pc[0-9]'
BASELINE=tools/boundary-baseline.txt
actual=$(grep -rcE "$PATTERN" crates/bbcore/src crates/bbcrsf/src crates/bbwire/src | grep -v ':0$' | sort)
if [ "${1:-}" = "--update" ]; then
    printf '%s\n' "$actual" > "$BASELINE"
    exit 0
fi
printf '%s\n' "$actual" | awk -F: '
    NR == FNR { base[$1] = $2; next }
    $2 > base[$1] + 0 {
        printf "boundary: %s has %d lines naming a board, pin or peripheral; baseline is %d\n", $1, $2, base[$1]
        bad = 1
    }
    END { exit bad }' "$BASELINE" -
