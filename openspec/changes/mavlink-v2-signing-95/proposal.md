# Proposal: MAVLink v2 message signing on the bbnav edge

Track: `design` (`area:safety-path`: decides which network peers can command the vehicle; adds exported `bbnav` signing surface that #24's runner consumes; changes a parser bound in the `mavlink-edge` spec)
Addresses: #95 (the #41 upgrade; markers `crates/bbnav/src/mavlink.rs:130,1356`)
Author: `claude` (`opus`, `high`)
Approved-by: coby (2026-11-27) sha256:aaaf35eda290

## Decisions you are making by approving

- **A network port with a key becomes commandable:** when an operator starts the ground-station port on a network address and gives it a signing key, ground stations holding the same key can switch modes and send velocity commands, judged by the same rules as software on the companion. A network port without a key stays telemetry-only and answers every command with "denied", as today.
- **Unsigned or forged traffic is ignored without an answer:** on a keyed network port, any frame that is unsigned, signed with the wrong key, or a replay of an earlier frame has no effect and gets no reply. That includes "hold" and, once arming exists, "disarm". The vehicle keeps doing what it was doing. A forged frame cannot block the real sender.
- **The key lives only in a file on the companion:** the key is a 32-byte file an operator copies onto the companion over SSH or USB. It is never sent or changed over MAVLink, never stored in parameters, never written to logs or the flight recorder, and never crosses the companion-to-flight-controller cable. A missing, wrong-sized or world-readable key file stops the companion from starting.
- **Starting motion needs agreeing clocks; stopping does not:** a signed command that starts or changes motion (teleop or autonomous mode, a velocity setpoint) is ignored if the sender's clock and the companion's clock differ by more than 5 seconds. A signed "hold" is still honoured when the clocks disagree, as long as it is not a replay and the sender's clock is not more than a minute behind the companion's. On a companion whose clock has not been set, remote ground stations can hold the vehicle but not drive it.
- **A fixed number of senders:** the companion tracks up to 64 signed senders. When all 64 places are used, a further new sender is ignored and the existing ones keep working. Only frames signed with the key can take a place, so a stranger cannot fill the table.
- **The vehicle's own telemetry is signed on a keyed network port:** ground stations that require signing can trust the vehicle's position and status. Loopback telemetry stays unsigned.
- **A companion restart can let one recent motion command be replayed (new, review round 1):** the companion forgets which signed frames it has seen when it restarts. Someone who recorded a signed command just before the restart can send it again once. For a hold the worst effect is that the vehicle holds. For a command that starts motion, sent within 5 seconds of the original, the vehicle switches back to that mode or follows that velocity for up to 300 ms before the deadman stops it. You chose B: any signed motion command dated at or before the companion's first clock reading is refused, and holds are honoured at once.
- **A ground station whose clock runs fast can still replay one motion command across a restart (new, review round 2):** signed motion commands are allowed from a ground station up to 5 seconds ahead of the companion's clock, so its commands can look newer than the companion's first reading after a quick restart. You choose: ignore every signed motion command for the first 5 seconds after each companion restart (A, recommended; holds still work at once, and the operator resends the command after that), accept and document the remaining window of up to 5 seconds (B), or save the replay record to disk (C).
- **Loopback can check signatures too:** software on the companion may be given the key. Its unsigned traffic is treated as today, and its signed frames count only if they verify. A signed fault-injection command from the network is always refused.
- **A documentation source is added to the provenance record:** the signing algorithm is taken from the MAVLink developer guide (CC BY 4.0), and SHA-256 comes from the `sha2` crate (MIT or Apache-2.0) that is already built into the workspace.

Arming and disarming over MAVLink stay refused on every port, signed or not, until the companion arm request (#90) lands. That is unchanged.

## Why

The #41 ruling makes a network-bound edge telemetry-only until signing exists (`crates/bbnav/src/mavlink.rs:2009-2033`), so remote command over plain IP is impossible. Signing is the only upgrade the owner accepts; a peer allowlist is not. The parser rejects every signed frame today (`:1020-1023`, `:1274-1278`).

## What Changes

- Parse the `MAVLINK_IFLAG_SIGNED` 13-byte trailer; raise the stream bound from 267 to 280 bytes.
- Add a sans-I/O signing verifier: SHA-256-48 check, per-`(sysid, compid, link_id)` replay table, clock windows; replay state changes only on a verified frame.
- Add `EdgeIngress::NetworkSigned`, chosen at construction when a network bind has a key; sign outbound frames on it.
- Add a key-file loader with permission checks and a redacted `Debug`. `#24` wires the CLI flag; none lands here.
- Review round 1: read-only received frames, unset-clock and refused-start replay fixes, keyed loopback, 48-bit exhaustion, and the `OPEN-Q-7` restart decision. Review round 2: the watermark samples the local clock before packet checks and ignores out-of-range readings; `OPEN-Q-8` covers a fast sender clock.
- Add `PROVENANCE.md` and `THIRD_PARTY_NOTICES` entries; add `sha2` as a direct `bbnav` dependency.

## Capabilities

### Modified Capabilities
- `mavlink-edge`: adds "Signed MAVLink v2 frame verification", "Signed-frame replay stream table", "Signed network ingress", "Signed start-command clock bound", "Signed outbound frames on NetworkSigned" "Keyed loopback verification" and "Local-only signing key provisioning"; modifies "Bounded MavlinkStreamParser input, retained buffer, outcomes, and resynchronization work", "Loopback-default MAVLink UDP bind policy" and "Bind-derived EdgeIngress fixed at construction".

## Impact

- `crates/bbnav/src/mavlink.rs`, `crates/bbnav/src/lib.rs`, `crates/bbnav/Cargo.toml`, `PROVENANCE.md`, `THIRD_PARTY_NOTICES`, `openspec/specs/mavlink-edge/spec.md`.
- Textual overlap with #101 (`DO_SET_MODE`, ordered first); whichever lands second rebases.
