# Reflex-SFM: FPGA LiDAR safety-field monitor

**What it is.** An FPGA design that receives a real 2D LiDAR (YDLIDAR T-mini Plus) and decides, deterministically and in hardware, whether anything is inside a **warning field** or a **protective field**. It drives OK / WARNING / DANGER / FAULT outputs and streams a status frame to a PC.

**Why it exists.** Industrial safety laser scanners on robots and AMRs work this way. So does machinery protection: a protection channel evaluates *alert* and *danger* setpoints and trips an output. This project builds that protection pattern in RTL and runs it through a full professional FPGA flow on **both** AMD/Xilinx and Intel/Altera tools. It is milestone 1 of the larger *Reflex* project, which aims at FPGA-native LiDAR perception and control.

**Not claimed:** any functional-safety certification. The design uses fail-safe *patterns*: an integrity check on every packet, a stale-sensor watchdog, latched trips, and FAULT as the default state on reset or loss of data.

## Architecture

```
                 ┌──────────┐  ┌──────────────┐  ┌────────────────┐  ┌──────────────┐  ┌──────────────────────┐
LiDAR TX ──────► │ sync_2ff │─►│ uart_rx      │─►│ ydlidar_parser │─►│ angle_interp │─►│ safety_field_monitor │──► LEDs: OK / WARN /
(asynchronous)   │ (CDC)    │  │ 16× oversamp │  │ FSM + XOR csum │  │ recip. ROM + │  │ setpoints, latch,    │    DANGER / FAULT
                 └──────────┘  └──────────────┘  └───────┬────────┘  │ DSP multiply │  │ stale-data watchdog  │
                                                         │           └──────────────┘  └──────────┬───────────┘
              ┌──────────┐   ┌─────────────┐             │                                        │
LiDAR RX ◄────│ uart_tx  │◄──│ cmd_seq     │   timestamp counter (latency: packet-end → decision)   │
              └──────────┘   │ A5 60 start │                                                        ▼
                             └─────────────┘                                      status frame ─► uart_tx ─► PC viewer
```

Stages hand data to each other with an AXI4-Stream-style `valid`/`ready` handshake. The RTL is SystemVerilog (`always_ff`, `always_comb`, `logic`, `enum`).

## Sensor protocol (from the open-source [YDLidar-SDK](https://github.com/YDLIDAR/YDLidar-SDK) source)

| Fact | Value | Source |
|---|---|---|
| Link | UART 230400 baud, 8N1 | `doc/Dataset.md` (Tmini Plus row); bring-up doc |
| Sample rate / scan rate | 4 kHz / 6–12 Hz | `doc/Dataset.md` |
| Sample width | The model table says 8-bit intensity → 3 bytes per sample. But the SDK's `tri_test` (the program that worked in bring-up) runs with intensity **off**, and the driver auto-switches the width after repeated checksum failures. **The real width is measured from a capture by checking which width makes the checksums pass (B1).** | `doc/Dataset.md` "true(8)"; `examples/tri_test.cpp`; `YDlidarDriver::getPointBytes()`, `calcCheckSum()` |
| Start / stop scan | `A5 60` / `A5 65` (the sensor is not single-channel, so it needs the command) | `core/common/ydlidar_protocol.h` `LIDAR_CMD_*`; Dataset "SingleChannel false" |
| Packet header | bytes `AA 55` (PH = 0x55AA, little-endian) | `core/common/ydlidar_protocol.h` `PH`, `PH1`, `PH2` |
| Header layout (10 bytes) | PH(2) · CT(1) · LSN(1) · FSA(2) · LSA(2) · CS(2) | `TRI_PACKHEADSIZE 10`; `YDlidarDriver::parsePoints()` |
| Sample | [intensity(1), if present] · distance(2, little-endian); in the 8-bit mode the distance's low 2 bits are flags (`d & 0xFFFC`) | `parsePoints()` |
| Angles | start/end angle (°) = (raw >> 1) / 64; interpolate linearly across LSN samples; add 360° if end < start | `parsePoints()` |
| Range | metres = distance / 4000 (triangle-protocol LiDARs) | `src/CYdLidar.cpp` range branch |
| Checksum | 16-bit XOR of the 4 header words (PH, CT\|LSN, FSA, LSA); then, per sample, XOR the intensity byte (zero-extended) if present, then XOR the 16-bit distance word; compare with CS | `YDlidarDriver::calcCheckSum()` |
| Start of scan | CT bit 0 (`CT_RingStart = 1`) | `ydlidar_protocol.h` `enum CT`. *To confirm on a real capture.* |

To confirm on real data (B1): the sample width (2 or 3 bytes — whichever makes the checksums pass), the CT bit-0 behaviour, and the range unit (place a wall at a measured distance).

## Key numbers (computed in Python, 8 Dec 2026)
- 100 MHz / (230400 × 16) = 27.127 → divisor **27** → actual 231 481 baud, **+0.47 %** error
- 1 bit = 4.34 µs = **434 clock cycles**; 1 byte (8N1) = 43.4 µs
- If samples are 3 bytes: 4 kS/s × 3 B = 12 000 B/s = **52 %** of the line's 23 040 B/s capacity, and a 40-sample packet = 130 B = **5.64 ms** on the wire
- Angular step: 0.54° (6 Hz) to 1.08° (12 Hz) per sample

## Hardware safety
Artix-7 I/O on the Arty's Pmod headers is **3.3 V**. The LiDAR's *supply* is 4.8–5.2 V (Dataset.md); its **UART logic level is not yet verified**. Until you have measured the TX line's idle voltage with a multimeter, the FPGA receives the LiDAR only by **replaying a capture through the Arty's own USB-UART**, which is a known-safe 3.3 V path. Wire the LiDAR directly only after the check, and add a level shifter if TX idles above 3.3 V.

## Flow (what each step proves)
| Step | Tool | JD requirement |
|---|---|---|
| Simulate, self-checking TB + SVA | Vivado xsim | simulation, verification, debug |
| Golden reference | Python (`model/`) on a real sensor capture | verification methodology |
| Lint | Verilator `--lint-only -Wall` | front-end flow: lint |
| CDC | Vivado `report_cdc` | front-end flow: CDC |
| STA + timing closure | XDC + `report_timing_summary`; break timing, fix by pipelining | STA, timing closure |
| Second vendor | Quartus Prime Lite + SDC + Timing Analyzer | Altera **and** Xilinx |
| Hardware debug | Arty A7-100T + ILA | board integration, bring-up |
| Scripted build | Tcl, non-project mode | tooling |

## Milestones
| # | Milestone | Status |
|---|---|---|
| B0 | Tools on PATH; safe capture of real LiDAR bytes | in progress |
| B1 | Python golden model of the protocol | — |
| B2 | `sync_2ff` + `uart_rx` + TB | — |
| B3 | `ydlidar_parser` + checksum; replay the capture vs golden | — |
| B4 | `angle_interp` (reciprocal ROM + DSP multiply, fixed point) | — |
| B5 | `safety_field_monitor` + timestamps + SVA | — |
| B6 | Tcl build, timing XDC, STA, `report_cdc`, lint; timing break → pipelining fix | — |
| B7 | Quartus Prime Lite build + SDC + Timing Analyzer | — |
| B8 | Hardware-in-the-loop replay + ILA; direct wiring after the voltage check | — |
| B9 | Results: Fmax, WNS, LUT/FF/BRAM/DSP, latency; demo video | — |
| B10 | Freeze | — |

## Layout
`rtl/` SystemVerilog sources · `tb/` testbenches · `model/` Python golden model · `constraints/xilinx` XDC · `constraints/intel` SDC · `scripts/` Tcl + capture tools · `captures/` raw sensor recordings (test vectors) · `docs/` notes and results
