# Thread, UART, and WiFi Liveness Hardening

## Goal

Prevent phone telemetry, WiFi module faults, UART overruns, and debug entry
points from starving the OpenART receive path or leaving task threads in an
unbounded wait. Existing protocol prefixes, ports, motion coefficients, and
normal successful behavior remain unchanged.

## Scheduling model

- UART8 receive is the highest-priority business path.
- The main/UI loop and WiFi worker run below UART8 consumption.
- Solver, departure, display, and shell work remain below communication paths.
- PIT and UART interrupt priorities are explicit. UART8 may preempt PIT because
  its callback only copies one byte into a ring; UART4/5 remain below PIT.

## WiFi data flow

- `ipsPhone_show` and `ipsPhone_try_show` never perform synchronous SPI I/O.
- IPS lines use per-line coalescing slots. A newer value replaces an older
  unsent value for the same line, and a failed send remains pending.
- Map forwarding keeps the existing reliable single pending slot.
- CAR/POS and generic diagnostic frames remain best-effort bounded queues.
- The WiFi worker uses short-timeout datagram sends and a bounded number of
  frames per service pass. Normal low-level drain loops also have packet caps.
- WiFi initialization runs in a guarded background thread with finite retries;
  failure disables WiFi transport without blocking UART/motion startup.

## UART safety

- UART4/5/8 hardware-overrun callbacks record the fault and discard the
  incomplete line. UART8 recovery flushes the untrusted backlog.
- UART4/5/8 transmissions use priority-inheritance mutexes so complete protocol
  frames cannot interleave between threads.
- Serial initialization is idempotent and completes hardware setup before the
  high-priority `omvmap` consumer starts.

## Bounded execution

- Production visual-guide timeout, retry, stale, denied, and desync exits are
  enabled. Pure visual debug mode keeps its explicit bypass behavior.
- Existing departure and debug solver threads are not forcibly deleted while
  they may own locks or motion state. Duplicate starts are cancelled/rejected.
- MSH-exposed initialization and demo entry points are idempotent where repeat
  execution could duplicate threads or reset live peripherals.

## Verification

- Compile-time guards and declarations must match both C and C++ callers.
- Search confirms no direct IPS phone call reaches synchronous SPI.
- Search confirms normal WiFi drain loops are bounded.
- Search confirms all UART8 protocol writes use the serialized wrapper.
- Keil remains the authoritative target build; board tests should inspect
  thread/memory status and deliberately disconnect WiFi during ABS tracking.
