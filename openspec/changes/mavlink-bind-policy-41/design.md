# Design: `mavlink-bind-policy-41`

Architect: `claude` (`opus`, `high`)

## Context

Inventory taken at `0a3f73a`, with every file opened in this session:
- #41 reconciled ruling (`sha256:83399003106f`): loopback `127.0.0.1:14550` is `LoopbackTrusted`. An explicit non-loopback bind logs loudly and runs `UntrustedNetworkTelemetryOnly`. There is no allowlist or override exception for commands. Signing is the only upgrade. The earlier ruling adds: "A peer can never claim a tier."
- `crates/bbnav/src/mavlink.rs:1297-1308`: `EdgeIngress { LoopbackTrusted, UntrustedNetworkTelemetryOnly }`.
- `:1860-1883`: on the untrusted variant, addressed `#76` gets `MAV_RESULT_DENIED` and produces no command; everything else is dropped. Tests at `:5317-5515`.
- `:1480-1495`: `new()` hard-codes `LoopbackTrusted` (audit #81 F12).
- `:1557-1559`: `set_ingress` can change trust at runtime. It is used only by tests (`:5480`, `:5511`).
- `:2008-2009`: `ARM_DISARM` denies `0.0` and `1.0`. Its shortcut cites closed #31-#34, but the live tracker is #90 (F18).
- `:129`: shortcut "add signing only if untrusted UDP exposure ... is introduced". That predates the ruling.
- `crates/bbnav/Cargo.toml:9-13`: `tokio` and no logging crate; workspace `Cargo.toml:31` enables no tokio `net` feature, so bbnav's dependency adds `features = ["net"]`. `main.rs` reports through `eprintln!`. `trunk.rs:156-186` uses a hand-rolled flag parser.
- No UDP socket exists yet; #24 adds `--mavlink-udp`. `docs/hardware/bench-wiring.md:420` (Gate 4) expects QGC on the LAN to render telemetry on `:14550`, which a telemetry-only bind serves.

## Goals / Non-Goals

- **Goals:** a loopback default that a network peer cannot reach; trust derived from the bound address and fixed for the socket's life; typed refusal of a network bind without the override; one loud startup line when the override is used; #41's two DoD tests.
- **Non-Goals:** MAVLink v2 signing; CLI flags and the runner (#24); audit F12's other items (velocity bounds, broadcast `target_system = 0`, unread `last_gcs_heartbeat_us`, transit freshness), which need their own issue; the arm request (#90).

## Decisions

### Decision 1 (`OPEN-Q-1`): where the bind policy lives
- **A (recommended):** a pure `MavlinkUdpBind::resolve(addr: &str, allow_network: bool) -> Result<MavlinkUdpBind, BindPolicyError>` in `mavlink.rs`, with getters `addr()`, `ingress()` and `startup_warning() -> Option<&'static str>`. Add `async fn bind_mavlink_udp(&MavlinkUdpBind) -> io::Result<(UdpSocket, EdgeIngress)>`, which binds and re-checks `local_addr()` against the resolved trust. *Cost:* about 80 LoC plus tests. *Blast radius:* `bbnav` only. *Forecloses:* nothing #24 needs.
- **B:** land the `--mavlink-udp` and `--mavlink-allow-network-bind` flags now on a stub `bbnav mavlink` subcommand. *Cost:* about 140 LoC, and #24 has to rework it. *Forecloses:* letting #24 shape its own CLI.
- **Adopter seam:** #24 calls `resolve` and then `bind_mavlink_udp`, prints `startup_warning()` to stderr, and passes the returned `EdgeIngress` to the adapter. If #24 skips `resolve`, the constructor change in Decision 2 still forces it to name a trust level.

### Decision 2 (`OPEN-Q-2`): constructor trust default (F12)
- **A (recommended):** `new(sysid, compid, domain, tier, ingress)` requires `EdgeIngress`. Delete `new_with_ingress` and `set_ingress`. *Cost:* about 27 mechanical test edits. *Blast radius:* `bbnav::mavlink`; there are no other callers. *Forecloses:* changing trust at runtime. Moving from network to loopback needs a rebind and a new adapter.
- **B:** keep `new` and make it default to `UntrustedNetworkTelemetryOnly`, so it fails closed. *Cost:* the same edits, because SITL tests need trust. *Forecloses:* nothing, but the default stays implicit.
- **C:** keep `new` as `LoopbackTrusted` and document it. *Cost:* none. *Forecloses:* nothing, and it leaves F12 open.
- **Adopter seam:** if you do nothing, the code does not compile, so it fails loudly.

### Decision 3 (`OPEN-Q-3`): which addresses count as loopback
- **A (recommended):** literal `SocketAddr` only. `127.0.0.0/8` and `::1` are loopback. Everything else is a network bind, including `0.0.0.0`, `::`, `::ffff:127.0.0.1` and LAN addresses. A hostname such as `localhost` is rejected as `NotALiteralAddress`, so no DNS lookup happens. Trust is per socket, not per datagram. *Cost:* lowest. *Forecloses:* trusting companion-local peers on an all-interfaces bind. Running both needs two sockets, which is #24's call.
- **B:** on an all-interfaces bind, trust each datagram whose source is `127.0.0.0/8`. *Cost:* per-datagram classification in #24's receive loop. *Forecloses:* nothing, but it relies on the kernel dropping spoofed loopback sources (Linux martian filtering), which `bbnav` cannot check. It also contradicts "a peer can never claim a tier".
- **Adopter seam:** an operator who writes `localhost:14550` gets an error that names `127.0.0.1:14550`.

### Error and warning surface
`BindPolicyError::{NotALiteralAddress(String), NetworkBindRequiresOverride(SocketAddr)}` implements `Display`. Each message names the override flag `#24` will add. The warning is a fixed string: `MAVLINK EDGE ON NETWORK ADDRESS <addr>: UNSIGNED, TELEMETRY ONLY, ALL INBOUND COMMANDS DENIED`. It is returned, not printed, because the library has no logger and `main` owns stderr.

## Physical outcomes (`.agents/rules/safety-path.md`)

| Case | Companion | Vehicle |
| --- | --- | --- |
| Default or `127.0.0.1` | starts, trusted | unchanged from today. Loopback peers (SITL, `bblink`) command under the existing `LinkTier` rules, and arm/disarm stay denied until #90 |
| Network address, no override | exits non-zero before the trunk opens | no companion commands. Disarmed stays disarmed and RC keeps P1. If armed and handed to the companion, P4 runs the #32 action (quad level descent, rover brake, boat zero thrust, then disarm) |
| Network address with override | starts, prints the warning, telemetry only | ground stations see telemetry, and every command gets a DENIED ack and no effect. The mux runs as if no ground station were present, as in the row above |
| All interfaces, hostname, mapped IPv4 | handled as a network address (or a hostname error) | same as the matching row above |

Evidence for every row is `modelled`, using host tests. Nothing has been `measured` on hardware.

## Test plan (independent oracles)

- Resolver table with literal expected outcomes: `127.0.0.1:14550` and `[::1]:14550` resolve trusted with no warning; `127.1.2.3:0` resolves trusted; `0.0.0.0:14550`, `[::]:14550`, `192.168.1.10:14550` and `[::ffff:127.0.0.1]:14550` give `NetworkBindRequiresOverride` without the override, and untrusted plus the warning with it; `localhost:14550` gives `NotALiteralAddress`. A wrong design that would fail this: `!ip.is_unspecified()` treated as loopback.
- DoD "not reachable from a non-loopback address": find a non-loopback local IPv4 by connecting a UDP socket to `192.0.2.1:9`, which sends no packet. Skip with a printed reason if there is none. As a positive control, a socket bound to `0.0.0.0:p0` receives a datagram sent to `<lan-ip>:p0`, which proves the path delivers. Then bind the default-policy socket on `127.0.0.1:p1`, send to `<lan-ip>:p1`, and expect no datagram within 500 ms. The control makes the timeout a bound, not a guess.
- DoD "ARM_DISARM from outside the policy is DENIED and produces no companion command": an adapter built from a resolved network bind denies `ARM_DISARM` `0.0` and `1.0`. Existing tests at `:5411-5412` cover the adapter. The new test runs from address to adapter.
- `cargo mutants -p bbnav -f crates/bbnav/src/mavlink.rs` scoped to the new functions.

## Risks / Trade-offs

- **CI host with no non-loopback interface:** the reachability test is skipped and logs the skip. The resolver table still pins the policy.
- **PR #91 overlap:** this is textual only. The rebase is mechanical.

## Migration Plan

1. Add the resolver, the bind helper, the tests and the re-exports.
2. Change the constructor, remove `set_ingress`, and update the test call sites.
3. Update the shortcuts at `:129` and `:2009`, archive the delta into `openspec/specs/mavlink-edge/spec.md`, and run `task verify`.

## Open Questions

- **`OPEN-Q-1` (owner ruling):** Decision 1: A (helper only, #24 adds the flags) or B?
- **`OPEN-Q-2` (owner ruling):** Decision 2: A (constructor requires ingress, `set_ingress` removed), B or C?
- **`OPEN-Q-3` (owner ruling):** Decision 3: A (per-socket, literal-only, fail closed) or B?
- **`OPEN-Q-4` (owner, does not block tasks):** no issue tracks MAVLink v2 signing, the upgrade that lifts telemetry-only. Should one be filed under M1.5 or Phase 4?
