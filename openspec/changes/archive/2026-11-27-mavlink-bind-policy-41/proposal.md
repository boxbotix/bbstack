# Proposal: Loopback-default MAVLink UDP bind with bind-derived edge trust

Track: `design` (`area:safety-path`: decides which network peers can command the vehicle; adds exported `bbnav` bind surface that #24's runner consumes)
Addresses: #41 (blocks #24), audit #81 F12 (trusted-by-default constructor) and F18 (`mavlink.rs:2009` marker)
Author: `claude` (`opus`, `high`)
Approved-by: coby (2026-11-27) sha256:3d63f699265f

## Decisions you are making by approving

- **Default start:** when the companion starts its ground-station port with no address given, it listens only on the companion itself. A laptop or ground station elsewhere on the network cannot reach it, so it cannot send the vehicle anything. Software on the companion, including the mesh daemon, can still command the vehicle as it does today.
- **Network address without the override:** when an operator gives the port a network address and leaves out the override, the companion refuses to start and prints why. A disarmed vehicle stays disarmed. The safety pilot's radio keeps full control.
- **Network address with the override:** when an operator gives a network address and the override, the companion starts and prints a warning. Ground stations on that network see live telemetry. Every arm, disarm, mode or velocity command they send is refused with a "denied" answer. The vehicle ignores them completely and keeps doing what its own authority rules say. With no other command source, that means the safety pilot flies it, or it runs its normal failsafe if it is armed and the pilot hands over.
- **"All interfaces" or an unusual address:** when an operator gives "all interfaces", a hostname, or an IPv4 address written in IPv6 form, the companion treats it as a network address. That means it needs the override and is telemetry-only, even for software on the companion itself. It never guesses that the address is local.
- **Trust comes only from the address:** code that builds the ground-station handler must say where its traffic comes from, and that is decided once, from the address the port is listening on. Nothing can switch an open port from untrusted to trusted while it runs, and no sender can claim to be local.

Arm and disarm over this port stay refused on every address until the companion arm-request work (#90) lands. That is unchanged.

## Why

Every adapter policy from the reconciled owner ruling on #41 (`sha256:83399003106f`) is already on `main`: `EdgeIngress` (`crates/bbnav/src/mavlink.rs:1297-1308`), the telemetry-only gate (`:1860-1883`) and the `ARM_DISARM` denial (`:2008-2009`). Nothing yet stops a caller from binding a network interface, and nothing ties the trust level to the socket. `MavlinkEdgeAdapter::new` (`:1482-1495`) silently grants `LoopbackTrusted`, and `set_ingress` (`:1557-1559`) can raise trust while the adapter runs. #24 is about to add the UDP socket, so this has to be settled first.

## What Changes

- Add a sans-I/O `MavlinkUdpBind` resolver in `bbnav::mavlink`. It takes a literal IP and port plus an explicit network override and returns the address, its `EdgeIngress` and the startup warning, or a typed error. Add a `bind_mavlink_udp` helper that binds a `tokio::net::UdpSocket` and checks the bound address again.
- Make the adapter constructor require an `EdgeIngress` and remove `set_ingress`.
- Bring the stale `// shortcut:` markers (`:129`, `:2009`) up to date with the ruling and #90.
- `#24` wires the `--mavlink-udp` and `--mavlink-allow-network-bind` flags onto this helper. No CLI flag lands here.

## Capabilities

### Modified Capabilities
- `mavlink-edge`: adds the requirements "Loopback-default MAVLink UDP bind policy" and "Bind-derived EdgeIngress fixed at construction".

## Impact

- `crates/bbnav/src/mavlink.rs` (resolver, bind helper, constructor, about 27 test call sites), `crates/bbnav/src/lib.rs` (re-exports), `crates/bbnav/Cargo.toml` (tokio `net` feature), `openspec/specs/mavlink-edge/spec.md`.
- This conflicts textually with open PR #91 (`mavlink.rs`, `mavlink-edge` spec). Whichever lands second rebases.
