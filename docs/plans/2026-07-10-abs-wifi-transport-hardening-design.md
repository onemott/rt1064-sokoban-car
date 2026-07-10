# ABS/WiFi Transport Hardening Design

## Goal

Remove blocking WiFi work from the UART8 map consumer, recover UART8 overflow
without parsing partial lines, and preserve one-protocol-frame-per-UDP-datagram
semantics for best-effort phone telemetry.

## Architecture

`omvmap` publishes maps into a single latest-value slot. The existing WiFi
thread owns the blocking map send and retries a failed send without delaying
UART8 parsing. The slot also records whether the existing "map received" IPS
notification must be emitted after successful forwarding.

Best-effort `#CAR#`, `#POS#`, and diagnostic `#IPS#` frames enter a small fixed
ring. Producers never perform WiFi I/O. The WiFi thread drains complete frames
using the existing data write followed by an explicit UDP `SEND_NOW`, so
adjacent protocol frames cannot depend on the module's 2 ms coalescing timer.
Queue overflow discards the oldest best-effort frame and keeps the latest
telemetry.

The driver exposes one atomic datagram operation that holds its transport busy
state across both data write and `SEND_NOW`. Existing fatal/stuck/path/photo
messages use the same operation, preventing any legacy sender from entering a
telemetry packet boundary.

UART8 consumption checks the overflow flag and pops the next byte in one
interrupt-disabled critical section. On overflow it atomically flushes the
backlog, re-arms ISR discard-until-newline mode, resets the line parser, and
aborts that drain pass.

## Compatibility

Protocol payloads and phone parser behavior do not change. Reliable direct map
and IPS APIs remain available to existing callers. `PWA_ENABLED=1` retains its
current no-op phone protocol behavior. No motion, solver, calibration, or
competition parameter is changed.

## Verification

- Prove `start_zone_handoff_accept_valid_map_payload()` no longer invokes a
  blocking WiFi API.
- Prove every best-effort frame is consumed with explicit `SEND_NOW`.
- Prove each UART8 byte pop atomically checks overflow first.
- Compile-check the edited C translation units where the local toolchain
  permits, and run repository/static protocol checks.
