#!/bin/sh
# SPDX-License-Identifier: Apache-2.0 OR MIT
#
# Static ELF symbol, vector, stack-guard, and disassembly verifier for `firmware/bbpilot`.
# Usage:
#   tools/check_firmware_elf.sh --source-gates
#   tools/check_firmware_elf.sh <path-to-elf>
set -eu

SYSROOT=$(rustc --print sysroot)
HOST=$(rustc -vV | awk '/^host:/ {print $2}')
LLVM_BIN="$SYSROOT/lib/rustlib/$HOST/bin"

if [ -x "$LLVM_BIN/llvm-nm" ]; then
    NM_BIN="$LLVM_BIN/llvm-nm"
else
    NM_BIN="nm"
fi

if [ -x "$LLVM_BIN/llvm-objdump" ]; then
    OBJDUMP_BIN="$LLVM_BIN/llvm-objdump"
elif command -v llvm-objdump >/dev/null 2>&1; then
    OBJDUMP_BIN="llvm-objdump"
else
    echo "check_firmware_elf: llvm-objdump not found (install rustup component llvm-tools-preview)" >&2
    exit 1
fi

if [ "${1:-}" = "--source-gates" ]; then
    if grep -q 'name = "panic-probe"' firmware/bbpilot/Cargo.lock; then
        echo "check_firmware_elf: panic-probe is forbidden in firmware/bbpilot/Cargo.lock" >&2
        exit 1
    fi

    if ! cargo tree --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf \
        -e features -i defmt-rtt --features bsp-ark-h7 | grep -q 'defmt-rtt feature "disable-blocking-mode"'; then
        echo "check_firmware_elf: defmt-rtt/disable-blocking-mode missing on bsp-ark-h7" >&2
        exit 1
    fi

    if ! cargo tree --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf \
        -e features -i defmt-rtt --no-default-features --features bsp-lucid-h7 | grep -q 'defmt-rtt feature "disable-blocking-mode"'; then
        echo "check_firmware_elf: defmt-rtt/disable-blocking-mode missing on bsp-lucid-h7" >&2
        exit 1
    fi

    if grep -Eq 'apb1lfzr1|apb2fzr1|set_tim[0-9]' firmware/bbpilot/src/bsp/mod.rs; then
        echo "check_firmware_elf: DBGMCU must not freeze PWM timers (TIM4/TIM5/TIM8) on SWD halt" >&2
        exit 1
    fi

    exit 0
fi

ELF="${1:?usage: tools/check_firmware_elf.sh [--source-gates | <elf-path>]}"
if [ ! -f "$ELF" ]; then
    echo "check_firmware_elf: ELF not found: $ELF" >&2
    exit 1
fi

SYMBOLS=$("$NM_BIN" "$ELF")

printf '%s\n' "$SYMBOLS" | grep -q ' T Reset$' || {
    echo "check_firmware_elf($ELF): missing 'T Reset' symbol" >&2
    exit 1
}
printf '%s\n' "$SYMBOLS" | grep -q ' T HardFault$' || {
    echo "check_firmware_elf($ELF): missing 'T HardFault' symbol" >&2
    exit 1
}
printf '%s\n' "$SYMBOLS" | grep -q ' T bbpilot_hard_fault_reset$' || {
    echo "check_firmware_elf($ELF): missing 'T bbpilot_hard_fault_reset' symbol" >&2
    exit 1
}
printf '%s\n' "$SYMBOLS" | grep -q '^24008000 A _stack_end$' || {
    echo "check_firmware_elf($ELF): _stack_end must equal 0x24008000 (32 KB MPU guard)" >&2
    exit 1
}
printf '%s\n' "$SYMBOLS" | grep -q '^24018000 A _stack_start$' || {
    echo "check_firmware_elf($ELF): _stack_start must equal 0x24018000 (64 KB usable stack)" >&2
    exit 1
}

if printf '%s\n' "$SYMBOLS" | grep -Eq 'defmt_rtt.*[0-9]+blocking_write'; then
    echo "check_firmware_elf($ELF): defmt_rtt::blocking_write must not be linked" >&2
    exit 1
fi

FAULT_STACK_HEX=$(printf '%s\n' "$SYMBOLS" | awk '$3 == "BBPILOT_FAULT_STACK" { print $1 }')
if [ -z "$FAULT_STACK_HEX" ]; then
    echo "check_firmware_elf($ELF): missing BBPILOT_FAULT_STACK symbol" >&2
    exit 1
fi
printf '%s\n' "$FAULT_STACK_HEX" | awk '
    {
        addr = strtonum_hex($1)
        if (addr < 604078080 || (addr % 8) != 0) {
            printf "check_firmware_elf: BBPILOT_FAULT_STACK (0x%s) must sit >= 0x24018000 in RAM with 8B alignment\n", $1 > "/dev/stderr"
            exit 1
        }
    }
    function strtonum_hex(h,    i, c, v, n) {
        n = 0
        for (i = 1; i <= length(h); i++) {
            c = tolower(substr(h, i, 1))
            v = index("0123456789abcdef", c) - 1
            if (v < 0) return -1
            n = n * 16 + v
        }
        return n
    }
'

# Enforce strict Bank 1 (`0x0800_0000..0x0810_0000`, 1024 KB) isolation so Bank 2 (`0x0810_0000..0x0820_0000`)
# parameter writes and sector erases never stall Cortex-M7 instruction/literal fetches or .data LMA loads.
"$OBJDUMP_BIN" -h "$ELF" | awk -v elf="$ELF" '
    function strtonum_hex(h,    i, c, v, n) {
        n = 0
        for (i = 1; i <= length(h); i++) {
            c = tolower(substr(h, i, 1))
            v = index("0123456789abcdef", c) - 1
            if (v < 0) return -1
            n = n * 16 + v
        }
        return n
    }
    $1 ~ /^[0-9]+$/ && NF >= 5 {
        sec = $2
        sz = strtonum_hex($3)
        vma = strtonum_hex($4)
        lma = strtonum_hex($5)
        bank1_base = 134217728
        bank2_base = 135266304
        bank2_end  = 136314880
        if (vma >= bank1_base && vma < bank2_end) {
            seen_flash_sec = 1
            if (vma >= bank2_base || (vma + sz) > bank2_base) {
                printf "check_firmware_elf(%s): section %s VMA 0x%s (size 0x%s) crosses into Bank 2 (>= 0x08100000)\n", elf, sec, $4, $3 > "/dev/stderr"
                bad = 1
            }
        }
        if (lma >= bank1_base && lma < bank2_end) {
            seen_flash_sec = 1
            if (lma >= bank2_base || (lma + sz) > bank2_base) {
                printf "check_firmware_elf(%s): section %s LMA 0x%s (size 0x%s) crosses into Bank 2 (>= 0x08100000)\n", elf, sec, $5, $3 > "/dev/stderr"
                bad = 1
            }
        }
    }
    END {
        if (!seen_flash_sec) {
            printf "check_firmware_elf(%s): no Flash sections detected in [0x08000000, 0x08100000)\n", elf > "/dev/stderr"
            exit 1
        }
        if (bad) exit 1
    }
'

HF_DISASM=$("$OBJDUMP_BIN" -d --disassemble-symbols=HardFault "$ELF")
printf '%s\n' "$HF_DISASM" | grep -Eq 'cpsid[[:space:]]+i' || {
    echo "check_firmware_elf($ELF): HardFault missing 'cpsid i'" >&2
    exit 1
}
printf '%s\n' "$HF_DISASM" | grep -Eq 'msr[[:space:]]+msp,' || {
    echo "check_firmware_elf($ELF): HardFault missing 'msr msp, ...' emergency stack pivot" >&2
    exit 1
}
printf '%s\n' "$HF_DISASM" | grep -Eq '<bbpilot_hard_fault_reset>' || {
    echo "check_firmware_elf($ELF): HardFault missing tail branch to bbpilot_hard_fault_reset" >&2
    exit 1
}
if printf '%s\n' "$HF_DISASM" | grep -Eiq '^[[:space:]]*[0-9a-f]+:.*([[:space:]](push|pop|stm|str|bl|blx)[[:space:].]|\[sp|sub(\.w)?[[:space:]]+sp)'; then
    echo "check_firmware_elf($ELF): HardFault touched stack before pivoting MSP:" >&2
    printf '%s\n' "$HF_DISASM" >&2
    exit 1
fi

# Audit every `sub(.w) sp, #imm` instruction across the entire ELF against half the 32 KB guard (16384 B).
"$OBJDUMP_BIN" -d "$ELF" | awk -v elf="$ELF" '
    function parse_imm(tok,    s, i, c, v, n) {
        sub(/^#/, "", tok)
        sub(/,$/, "", tok)
        if (tok ~ /^0x/ || tok ~ /^0X/) {
            s = tolower(substr(tok, 3))
            n = 0
            for (i = 1; i <= length(s); i++) {
                c = substr(s, i, 1)
                v = index("0123456789abcdef", c) - 1
                if (v < 0) return -1
                n = n * 16 + v
            }
            return n
        }
        if (tok ~ /^[0-9]+$/) return tok + 0
        return -1
    }
    /sub(\.w)?[[:space:]]+sp,/ {
        for (i = 1; i <= NF; i++) {
            if ($i ~ /^#/) {
                imm = parse_imm($i)
                if (imm > max_imm) max_imm = imm
                if (imm > 16384) {
                    printf "check_firmware_elf(%s): stack frame sub sp #%d exceeds 16 KB safety ceiling (32 KB guard)\n", elf, imm > "/dev/stderr"
                    bad = 1
                }
            }
        }
    }
    END {
        if (bad) exit 1
    }
'
