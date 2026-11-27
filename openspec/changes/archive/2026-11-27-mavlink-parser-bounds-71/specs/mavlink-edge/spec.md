## ADDED Requirements

### Requirement: Bounded MavlinkStreamParser input, retained buffer, outcomes, and resynchronization work
`MavlinkStreamParser::push_bytes` SHALL accept at most `MAVLINK_STREAM_MAX_BATCH_BYTES` (`4096`) bytes per call, rejecting a larger input whole with one `Err(MavlinkError::BatchTooLarge { len, max })` and unchanged state; retain fewer than `267` bytes between calls without growing its reserved buffer; return at most one outcome per byte consumed; and resynchronize in linear work with outcomes independent of input chunking.

#### Scenario: Magic-byte runs, fragmented frames, and oversized batches stay bounded and resynchronize
- **WHEN** a run of `N` `0xFD` bytes followed by a valid `#0 HEARTBEAT` is pushed in chunks of 1 to `4096` bytes, a full `4096`-byte batch is pushed alone, a `4097`-byte batch arrives between the halves of a split heartbeat, and an exactly `4096`-byte non-magic batch is pushed
- **THEN** outcomes are `N − 1` `UnsupportedIncompatFlags(0xFD)`, one `UnsupportedIncompatFlags(9)`, then `Ok(heartbeat)` at every chunking, the oversized batch yields only `BatchTooLarge { len: 4097, max: 4096 }` and the split heartbeat still decodes, the exact-limit batch yields one `NonV2Magic(0)`, and after every call the retained length is below `267`, capacity is unchanged, and the bytes moved by compaction are below `267`
