# ABS/WiFi Transport Hardening Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Prevent WiFi backpressure and UART8 overflow recovery races from interrupting ABS updates while preserving all current phone functions.

**Architecture:** The existing WiFi thread consumes a single reliable map slot and a bounded best-effort telemetry ring. UART8 uses an atomic overflow-aware pop operation and discards through the next line boundary after recovery.

**Tech Stack:** RT-Thread C/C++, RT1064 UART ISR, WiFi-SPI UDP transport, Android phone protocol.

---

### Task 1: Add deferred WiFi transmit ownership

**Files:**
- Modify: `Project/CODE/WIFI_SPI.c`
- Modify: `Project/CODE/WIFI_SPI.h`

1. Add one pending-map slot with retry semantics.
2. Add a fixed telemetry ring whose producers never call the WiFi driver.
3. Drain both from `wifi_spi_assistant_thread_entry()`.
4. Preserve the existing map and IPS payloads.

### Task 2: Add explicit datagram send result

**Files:**
- Modify: `Project/CODE/zf_device_wifi_spi.c`
- Modify: `Project/CODE/zf_device_wifi_spi.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/serial_uart.c`

1. Add a helper that writes one complete buffer and immediately issues UDP
   `SEND_NOW`.
2. Return success/failure so reliable map jobs can retry.
3. Move existing fatal/stuck/path/photo UDP pairs to the atomic operation.
4. Keep the existing APIs for compatibility.

### Task 3: Harden UART8 drain recovery

**Files:**
- Modify: `Project/CODE/serial_uart.c`

1. Replace the separate overflow check and drain loop with an atomic
   overflow-aware byte pop.
2. Flush and re-arm discard-through-newline when overflow is observed.
3. Move both map forwarding paths in `omvmap` to the deferred map API.

### Task 4: Verify and commit

**Files:**
- Verify all modified files and protocol call sites.

1. Check active compile-time paths for `PWA_ENABLED=0/1`.
2. Check no blocking WiFi call remains in the OK:MAP accept function.
3. Check protocol prefixes and Android parser remain unchanged.
4. Run available syntax/static checks.
5. Complete the four project commit checks and commit atomically.
