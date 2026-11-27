# Design: Bounded MAVLink Stream Parser Work, Memory, and Batch Size (#71)

## Context

Inventory opened this session (`main` = `0a3f73a`; branch = `def3a57`):

- `main:crates/bbnav/src/mavlink.rs:1205-1206`: rustdoc calls `MavlinkStreamParser` "bounded"; `:1207` derives `Default` (empty `Vec`, zero capacity) while `:1214-1218` `new()` reserves `2 * MAVLINK_V2_MAX_FRAME_LEN`.
- `main:…/mavlink.rs:1221-1271` `push_bytes`: `:1223` appends the whole input; on every resync error `:1265` `remove(0)` then `drain(..next)` shift the remainder. For `[0xFD; N]` each byte is a candidate with nonzero `incompat_flags`, so there are N−2 errors and ~N²/2 bytes moved. Capacity grows to the largest chunk.
- `main:…/mavlink.rs:653-686` `MavlinkError` is a plain exhaustive `pub enum`; `crates/bbnav/src/lib.rs:16` re-exports it and `MavlinkStreamParser`.
- Callers: only tests in `mavlink.rs` (`git grep push_bytes`); #24 (UDP runner) will be the first production caller. No workspace crate depends on `bbnav` (`Cargo.toml:7` member only).
- `git log -S 'remove(0)'` → `27fb427` (#23/#29) introduced the loop; nothing has changed it since.
- Spec: `openspec/specs/mavlink-edge/spec.md:12-13` asserts resync behavior but states no bounds.

## Goals / Non-Goals

- **Goals:** linear resync work; a defined per-call input limit, retained-buffer bound, and per-call outcome bound; a documented caller contract at the limit; unchanged resynchronization outcomes.
- **Non-Goals:** the UDP runner (#24), MAVLink signing, inbound authentication (#41), coalescing repeated errors.

## Decisions

### D1 — Scan strategy
- **A (chosen): cursor + one `drain(..cursor)` per call.** Each loop step advances the cursor by ≥ 1 byte or stops; per-byte cost is ≤ one header check plus one ≤ 267-byte CRC. Smallest diff to the existing loop; keeps outcomes byte-identical. Forecloses nothing.
- **B: ring buffer (`VecDeque`).** Removes even the single compaction, but slices are no longer contiguous, so `decode_frame(&[u8])` needs a copy or a `make_contiguous` per frame. More code, same bound.
- **Adopter seam:** none; `push_bytes` keeps its signature.

### D2 — Oversized input (`OPEN-Q-2`, owner ruling)
- **A (recommended): reject whole.** Over-limit input returns exactly one `Err(BatchTooLarge { len, max })`; buffer and partial frame are untouched. Bounds memory and outcomes per call. A datagram caller drops it; a stream caller must chunk.
- **B: accept any length, process internally in limit-sized pieces.** No caller contract, but the returned `Vec` still grows with input (one outcome per corrupt byte), so result memory is unbounded by the parser.
- **C: truncate to the limit.** Silently loses bytes and desynchronizes; rejected.
- **Adopter seam:** a stream reader that passes a read buffer larger than the limit without chunking gets one error per read and decodes nothing; a test against the limit catches it immediately.

### D3 — Limit value (`OPEN-Q-1`, owner ruling)
- **A (recommended): 4096 bytes.** Above a typical MTU-sized (≤ 1500 B) MAVLink datagram and a common serial read size; worst case per call is 4362 outcomes.
- **B: 65,507 bytes (largest IPv4 UDP payload).** Never rejects a datagram; worst case ~65.8k outcomes and a ~66 KB reserved buffer per parser.
- **C: 1500 bytes.** Tightest; rejects jumbo-frame or loopback datagrams that carry many frames.
- **Adopter seam:** the constant is `pub` and re-exported, so the #24 runner sizes its receive buffer from it.

### D4 — Error-type compatibility (`OPEN-Q-3`, owner ruling)
- **A (recommended): add `BatchTooLarge { len, max }` to the existing exhaustive `MavlinkError`.** No external crate matches it today; a future one gets a compile error, not a silent miss.
- **B: also mark `MavlinkError` `#[non_exhaustive]`.** Future variants become non-breaking, but every external `match` needs a wildcard, which hides new kinds.
- **C: return `Result<Vec<_>, BatchTooLarge>` from `push_bytes`.** Separates the call-level error from per-frame errors, but changes every caller's signature.

### D5 — Retained memory
- Reserve `MAVLINK_V2_MAX_FRAME_LEN - 1 + MAVLINK_STREAM_MAX_BATCH_BYTES` in `new()`, with `Default` delegating to `new()`. The loop stops early only on a `0xFD` candidate shorter than its frame, so it retains < 267 bytes and never reallocates. Alternative: leave the derived `Default` (zero capacity, grows once to ≤ 2× the bound); rejected because two constructors would then have different bounds.

## Risks / Trade-offs

- A real datagram over the limit is dropped (D3). The #24 runner should log it.
- Worst-case CPU is still ~267 CRC bytes per input byte (every byte a header-valid, CRC-bad candidate). That is linear and inherent to byte-wise resync.
- The work counter `shifted_bytes` is `#[cfg(test)]`-only, so the bound is checked in tests, not observed in production.

## Migration Plan

None: no persisted state, no wire change. Test citations move to the new requirement; archive on landing.

## Open Questions

- **OPEN-Q-1 (owner ruling):** limit value, D3 Option A / B / C.
- **OPEN-Q-2 (owner ruling):** oversized-input behavior, D2 Option A / B.
- **OPEN-Q-3 (owner ruling):** error compatibility, D4 Option A / B / C.
