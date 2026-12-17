# Resource limits

The Mega has **8,192 bytes of SRAM**. Arduino's build summary counts global and static allocations. Stack frames, interrupt context and runtime allocations share the remainder. Compare builds with the same board package and feature flags.

| Pi link storage | Purpose |
| --- | --- |
| 512-byte receive ring | 511 usable bytes, about 25.5 ms of continuous traffic at 200000 baud with interrupts serviced and no foreground reads |
| 320-byte frame buffer | Maximum accepted frame including the header. TLVs are read in place after validation. |
| Two 256-byte transmit slots | Build directly in a free slot. The transmit interrupt releases it after handing off its final byte. |

One byte arrives every 50 µs at full rate. A larger ring cannot compensate for long periods with interrupts disabled. For losses, check hardware overruns and framing errors separately from software drops, invalid frames and full transmit queues. [StatusReporter](../arduino/src/modules/StatusReporter.cpp) prints fault deltas over USB. Enable `DEBUG_REPORT_VERBOSE` only when detailed timing is useful.

Use the [loopback and traffic tests](../tests/README.md) to check the physical link. Repeat with production firmware and representative motor and sensor load to check timing margins.
