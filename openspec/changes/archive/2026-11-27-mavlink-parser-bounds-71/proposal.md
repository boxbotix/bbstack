# Proposal: Bounded MAVLink Stream Parser Work, Memory, and Batch Size

Track: `design` (adds exported `bbnav` surface: a batch-size constant, a new `MavlinkError` variant, and whole-batch rejection behavior)
Addresses: #71 (audit #68 F3); unblocks #24
Author: `claude` (`opus`, `high`)
Approved-by: coby (2026-11-27) sha256:d3a0fb782082

## Decisions you are making by approving

- When a ground station or a noisy link sends a long run of corrupt bytes that look like frame starts, the companion computer works through them in time proportional to their length instead of time proportional to its square, and still recovers every valid frame that follows, however the bytes are split across reads.
- When one read or network packet handed to the parser is larger than the size limit, the parser rejects that whole input with one typed error and keeps any frame it was already partway through; any commands inside the rejected input are dropped, so the vehicle keeps doing what the existing command timeouts and failsafes already say it does.
- When the companion runs for a long time, the parser's memory stays at a fixed size reserved at startup instead of growing to match the largest input it has ever seen, and each call returns no more results than the bytes it consumed.
- When code outside the companion crate matches on every MAVLink error kind, it must handle the new oversized-input error; today no other crate depends on the companion crate, so nothing breaks.

## Why

On `main`, `crates/bbnav/src/mavlink.rs:1221-1271` appends the whole input (`:1223`) and, for each rejected candidate, shifts the buffer with `remove(0)` (`:1265`) and `drain`. A `[0xFD; N]` input yields N−2 errors and moves about N²/2 bytes, and the buffer keeps the capacity of the largest chunk ever pushed, despite the type's "bounded" rustdoc (`:1205`). The #24 UDP runner will feed it untrusted datagrams.

## What Changes

- Cursor scan with one compaction per `push_bytes` call; resynchronization outcomes are unchanged.
- `MAVLINK_STREAM_MAX_BATCH_BYTES` (proposed `4096`, `OPEN-Q-1`) caps each call; larger input returns one `Err(MavlinkError::BatchTooLarge { len, max })` and leaves parser state untouched (`OPEN-Q-2`).
- `new()` and `Default` reserve `MAVLINK_V2_MAX_FRAME_LEN - 1 + MAVLINK_STREAM_MAX_BATCH_BYTES` bytes once; at most 266 bytes are retained between calls.
- `MavlinkError` gains `BatchTooLarge` and stays exhaustive (`OPEN-Q-3`).
- Caller contract (rustdoc): stream readers split with `chunks(MAVLINK_STREAM_MAX_BATCH_BYTES)`; datagram readers drop an oversized datagram.

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `mavlink-edge`: adds a requirement bounding `MavlinkStreamParser` input per call, retained buffer, outcomes per call, and resynchronization work.

## Impact

- Code: `crates/bbnav/src/mavlink.rs`, `crates/bbnav/src/lib.rs` (re-export). Implemented ahead of this approval at `def3a57` on PR #91; it changes only if a ruling differs from Option A.
- No wire-format, safety-path, or firmware change. No other workspace crate depends on `bbnav` (`Cargo.toml:7` lists it as a member only).
