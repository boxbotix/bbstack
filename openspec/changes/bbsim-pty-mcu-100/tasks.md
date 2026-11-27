## 1. Design Approval Gate

- [ ] 1.1 Owner rules `OPEN-Q-1` (D1 pty dependency) and `OPEN-Q-2` (D2 macOS line-speed handling) and approves `proposal.md` + `design.md` — Hold: OPEN-Q proposal awaits owner approval — Premise: `design.md` Decisions D1, D2 and Open Questions. Check: `Approved-by:` carries the `ateam state spec-queue` digest and `ateam state spec-check` is clean with this hold removed; if a ruling picks a non-recommended option, tasks 2-3 are rewritten before implementation.

## 2. `bbsim mcu --pty` (`sitl-physics`)

- [ ] 2.1 Add the D1 dependency to `crates/bbsim/Cargo.toml` with `default-features = false` — Premise: `crates/bbsim/Cargo.toml:9-12`; `Cargo.lock` already carries `mio-serial 5.0.7`. Check: `git diff Cargo.lock` adds only a `bbsim` dependency edge, no `[[package]]` block.
- [ ] 2.2 Add `crates/bbsim/src/pty_mcu.rs`: a tick function over the `O_NONBLOCK` pty master plus the wall-clock loop per D3; wire `mcu --pty [--domain rover|quad|boat]` into `crates/bbsim/src/main.rs` — Premise: `main.rs:5-22`; `reflex_node.rs:91`, `:157`, `:173`, `:237`. Check: a test cited `sitl-physics / Pseudo-terminal simulated MCU for the unchanged companion trunk binary` runs both scenario halves on a real pty pair with literal expectations (Pong seq equals the Ping's literal seq; no tick exceeds the budget with nobody reading); a `cargo mutants -f crates/bbsim/src/pty_mcu.rs` run reports 0 missed, or each survivor is named with its reason.

## 3. `open_serial_trunk` on ptys (`wire-link`)

- [ ] 3.1 Per the `OPEN-Q-2` ruling, add the macOS `ENOTTY` + `/dev/ttys<digits>` retry with baud `0` — Premise: `crates/bbnav/src/trunk.rs:1021-1028`, `:1037-1043`; `serialport-4.10.1/src/posix/termios.rs:88-100`. Check: a pure predicate test cited `wire-link / Companion trunk opens Linux and macOS pseudo-terminals` covers the scenario's literal paths; `cargo mutants -f crates/bbnav/src/trunk.rs -F <predicate>` reports 0 missed.
- [ ] 3.2 Add the pty open test (both ends held, first open succeeds, second fails on the lock, bytes reach the master) and make the existing assertion at `trunk.rs:6889-6893` fail for the lock on macOS too — Premise: `trunk.rs:6856-6893`; `.github/workflows/ci.yml:20` (Linux CI). Check: passes on macOS locally and on Linux in CI; with the retry removed (`cp` + SHA-256 copy) it fails on macOS (`detection`).

## 4. Smoke and land

- [ ] 4.1 Run `bbsim mcu --pty` and `bbnav trunk --serial-port <path> --duration-ms 3000` on macOS; paste the final status line (`clock_locked=true`) into the PR body. Linux smoke is covered by 3.2 in CI plus a Linux run if a host is available. Check: PR body quote.
- [ ] 4.2 Archive the change, `task verify` green with pinned `ateam v0.4.6`, mark the PR ready and run `ateam review request <n>` — Premise: `.agents/protocol.md` § 2 step 5. Check: a `reviewed-by` record not weaker than `claude (opus, high)`, cross-provider per `.agents/review-policy.json`.
