# Nucleo_OSPI

> **Superseded (2026-12-11):** SDR is now part of
> [Nucleo_OSPI_DTR](https://github.com/dheijl/Nucleo_OSPI_DTR) (command
> `s1` / `s2`: SDR without / with the sample shift), with the Au design
> `nucleo_ospi_dtr` in AlchitryAuTests. That firmware has MDMA (a
> continuously running CLK), PRBS tests and automatic calibration, and is
> clean up to 140 MHz on 8 lines with `s2`. The results below were
> measured with the HAL's byte-by-byte FIFO access, which stalls CLK
> between data cycles. This firmware stays as history.

NUCLEO-H723ZG (STM32H723ZG) as an **OCTOSPI controller** for the Alchitry Au.
This is the octal follow-up to [Nucleo_SPI](../Nucleo_SPI), which runs single-bit
SPI1 mode 1 reliably up to 88 MHz. The FPGA side is `nucleo_ospi` in
AlchitryAuTests (wiring, design and timing in its README). The original plan
is in `AlchitryAuTests/teensy_spi/OCTOSPI_H723_notes.md`.

PlatformIO, `env:nucleo_h723zg`, STM32duino Arduino with direct `HAL_OSPI_*`
calls, `upload_protocol = stlink`. `Serial` is USART3, the ST-LINK virtual COM
port, at 115200 baud.

## Pin choice

The H723 has two OCTOSPI peripherals behind an I/O manager (OCTOSPIM) with
two pin ports, P1 and P2. Either peripheral can drive either port. This
project uses **OCTOSPI1 on port 1**. All 10 signals are free with the
**default solder bridges**, and most of them are on Zio connector **CN10**,
where ST labels the QSPI group D26-D31. IO4-IO7 (PE7-PE10) are on the same
connector.

Sources: datasheet DS13313 (pin table and Table 8, alternate functions),
UM2407 (Nucleo-144 MB1364 user manual: Tables 13, 14 and 18-22). The AF numbers
also match the STM32duino core's `PeripheralPins.c` for this variant. Both PDFs
are in `AlchitryAuTests/nucleo_spi`.

| Signal | MCU pin | AF  | Header pin              | Zio name        | Notes                                     |
| ------ | ------- | --- | ----------------------- | --------------- | ----------------------------------------- |
| NCS    | PG6     | 10  | CN10-13                 | D26 (QSPI_CS)   | SB59 ON (default)                         |
| CLK    | PF10    | 9   | CN9-11 (or CN12-42)     | A5              | SB60 ON (default); GND next to it, CN9-12 |
| IO0    | PD11    | 9   | CN10-23                 | D30             |                                           |
| IO1    | PD12    | 9   | CN10-21                 | D29             |                                           |
| IO2    | PF7     | 10  | CN9-26 (or CN11-11)     | D62             | was PE2, see [IO2](#io2-pf7-not-pe2)      |
| IO3    | PD13    | 9   | CN10-19                 | D28             |                                           |
| IO4    | PE7     | 10  | CN10-20                 | D41             |                                           |
| IO5    | PE8     | 10  | CN10-18                 | D42             |                                           |
| IO6    | PE9     | 10  | CN10-4                  | D6              | SB28 ON (default)                         |
| IO7    | PE10    | 10  | CN10-24                 | D40             |                                           |
| DRQ    | PE14    | -   | CN10-8                  | D4              | GPIO input, pull-down                     |
| DQS    | (PB2)   | 10  | CN10-15                 | D27 (QSPI_CLK)  | later, for DTR; not configured yet        |
| GND    |         |     | CN10-5, 17, 22, 27      |                 | also CN9-12 next to CLK                   |

- In 1-line mode IO0 is the controller's output (like MOSI) and IO1 its input
  (like MISO). Quad mode uses IO0-IO3.
- All of these pins are `_h` I/Os (high-speed capable). The firmware sets them
  to very high speed and turns on the I/O compensation cell, the conditions
  the datasheet's OCTOSPI timings assume.
- Two things to watch while wiring: IO2 goes to CN9-26 (PF7) on the Nucleo.
  Use several ground wires, including CN9-12, which sits next to CLK.

### Why CLK is on PF10 and not PB2

PB2 (CN10-15, "QSPI_CLK") is the obvious CLK pin, but on port 1 it's also the
only **DQS** pin that's free without soldering:

| P1_DQS pin | Conflict                                               |
| ---------- | ------------------------------------------------------ |
| PB2 (AF10) | none, if CLK goes elsewhere                            |
| PA1 (AF12) | Ethernet RMII REF_CLK, driven by the PHY: open SB57    |
| PC5 (AF10) | Ethernet RMII RXD1, driven by the PHY: open SB29       |

DQS is part of the bring-up plan (step 4: DQS, then DTR). Putting CLK on PF10
now keeps PB2 free for DQS, so nothing needs rewiring later. The other CLK
pin, PA3, is AF12 and sits on CN9-1 (A0).

### IO2: PF7, not PE2

IO2 started on PE2 (CN9-14). On hardware (2026-12-04, all jumpers 10 cm)
every line passed up to 95 MHz on 8 lines, and at 100 MHz every READ error
was IO2 alone reading the previous bit (0x30 read as 0x34, 0x25 as 0x21...),
while the other seven lines and all writes were fine. PE2 is the only data
pin that also runs to a second Zio pin (below), which adds track and
capacitance to the line. So IO2 moved to **PF7** (AF10, CN9-26, also on morpho
CN11-11). If IO2 is still the late line on PF7, the cause is on the Au side
(its IO2 pin T7 is paired with NCS).

The original PE2 notes:

PE2 is wired to two Zio pins, CN9-14 (D56, SAI_A_MCLK) and CN10-25 (D31,
QSPI_BK1_IO2). By default SB67 is ON, and UM2407 Table 14 says that in that
case "QSPI_BK1_IO2 cannot be used (D31 of CN10)". So take PE2 from **CN9-14**,
or from morpho **CN11-46**, which is always connected. Alternatively, check
CN10-25 to CN11-46 for continuity. **PF7** (AF10, CN9-26 / CN11-11) is an
IO2 alternative without that question.

### DRQ

Any GPIO would do. PE14 keeps DRQ on CN10. Avoid PE13 (D3): EXTI line 13 is
shared with the user button on PC13, in case DRQ becomes an interrupt.

### Pins to avoid

| Pin(s)                       | Port 1 function     | Why not                                                         |
| ---------------------------- | ------------------- | --------------------------------------------------------------- |
| PA7, PB13, PC1, PC5, PA1, PA2 | IO2, IO2, IO4, DQS, IO3/DQS, IO0 | Ethernet PHY (RMII) by default (UM2407 Table 13)  |
| PB0                          | IO1                 | user LED LD1                                                    |
| PB6                          | NCS                 | LPUART1 / VCP option                                            |
| PC2, PC3                     | IO2/IO5, IO0/IO6    | on the LQFP144 only the analog PC2_C/PC3_C exist (+4 ns, 47 MHz DTR) |
| PA3                          | IO2, CLK            | AF6/AF12; fine, but CN9-1 (A0)                                  |

### Port 2

A complete octal set exists on port 2 as well: IO0-IO3 PF0-PF3, CLK PF4, NCLK
PF5, IO4 PF15, IO5 PG1, IO6 PG10, IO7 PG11, NCS PG12, DQS PF12/PG7/PG15. But
its only IO7 pin, PG11, is Ethernet RMII TX_EN (SB27 ON by default), and PG7
is the USB overcurrent input (SB76). Port 1 avoids both.

## OCTOSPI speed (DS13313, Tables 76-78)

| Mode                    | Max CLK | Condition                    |
| ----------------------- | ------- | ---------------------------- |
| SDR                     | 140 MHz | 2.7-3.6 V, 20 pF load        |
| SDR                     | 90 MHz  | 1.71-3.6 V, 20 pF load       |
| DTR without DQS         | 87 MHz  |                              |
| DTR with DQS            | 100 MHz | DHQC must be enabled         |

SDR input setup 3.0 ns, input hold 1.5 ns (delay block bypassed), output valid
at most 1 ns. The sample shift (`SSHIFT`, half a cycle later) and the delay
block (DLYB) can move the sampling point.

## Firmware

`src/main.cpp`: wait for DRQ, then read 196 bytes from the Au and write the
"quick brown fox" text to it. Print `TX: <hex>` / `RX: <hex>` lines and the
elapsed time. Yellow LED = waiting for DRQ, green toggles per transaction,
red = OCTOSPI error.

**CLK:** OCTOSPI1's kernel clock is PLL2R at 2 x CLK (HSE 8 MHz / M 4 = 2 MHz
reference, VCO at 400 MHz or more), and the OCTOSPI prescaler divides it by 2.
That gives any whole MHz with a 50% duty cycle, the same approach as PLL3 for
SPI1 in Nucleo_SPI. PLL2 also feeds SDMMC, which is not used. CLK starts at
10 MHz (bring-up step 1). The cap is 140 MHz (the datasheet's SDR limit). The
highest OCTOSPI kernel clock (2 x CLK) is still to be checked in RM0468.

**Serial commands** (end with a newline):

| Command  | Action                                                   |
| -------- | -------------------------------------------------------- |
| `f<MHz>` | set CLK, e.g. `f50` (2..140)                             |
| `l<n>`   | data bus width: `l1`, `l4` or `l8`                       |
| `d<n>`   | dummy cycles before read data, 0..31 (the Au needs 8)    |
| `s<n>`   | sample shift: `s0` none, `s1` half a cycle later         |
| `y<n>`   | delay block: `y0` bypassed, `y1`..`y128` sample later (tap 1, unit n-1); see below |
| `t`      | one transaction now, without DRQ (scope checks)          |
| `?`      | print CLK and bus settings                               |
| `r<n>`   | loopback test: n transfers (`r0` until stopped)          |
| `n<n>`   | loopback bytes per transfer, 1..256 (default 256)        |
| `z<n>`   | loopback data seed (default 1)                           |
| `v<n>`   | `v1`: hex of the data after each loopback error          |

**Loopback test** (`r<n>`, driven by AlchitryAuTests
`nucleo_ospi/loop_test.py`): per transfer the Nucleo writes pseudo-random
data with the Au's loop write (opcode + 0x10: stored, not echoed, no DRQ),
reads it back with a loop read and compares; only errors, a progress line
per second and a summary are printed (about 17,800 transfers of 256 bytes
per second). Results under "Loopback runs" below.

### Transaction format

Settled with the FPGA design (`AlchitryAuTests/nucleo_ospi`). All SDR, no
address phase, CLK low while NCS is high (clock mode 0). The instruction is
always 8 cycles on IO0, and the opcode tells the Au how many lines the data
uses. These are the usual flash opcodes for 1-1-1, 1-1-4 and 1-1-8:

| Transaction | `l1`   | `l4`   | `l8`   | Dummy cycles | Data                    |
| ----------- | ------ | ------ | ------ | ------------ | ----------------------- |
| read        | `0x03` | `0x6B` | `0x8B` | 8            | 196 bytes, Au -> Nucleo |
| write       | `0x02` | `0x32` | `0x82` | 0            | 196 bytes, Nucleo -> Au |

- 1-line data: write on IO0, read on IO1. 4-line: IO0-IO3, high nibble
  first. 8-line: IO0-IO7.
- The Au has 8 dummy cycles built in. `d<n>` with another value shifts the
  read data by whole cycles, which is only useful as a check.
- During the dummy cycles the bus turns around: the Nucleo stops driving
  after the instruction, and the Au starts one cycle before the data. Data
  lines have weak pull-ups.
- A read returns the Au's current line, then 0xFF filler. Unknown opcodes
  are ignored.
- **Sample shift:** the Au changes read data on the falling CLK edge, as a
  flash does. With `s0` it is sampled half a cycle later, which limits CLK
  to about 48 MHz (slow-corner timing analysis of the Au design). Use `s1`
  above that: a full cycle, about 97 MHz.

### Delay block (`y<n>`)

The OCTOSPI's delay block (DLYB) delays its sampling clock. `y<n>` turns it on
with tap 1 and unit delay n-1, without calibration. The delay is a fixed part
(unknown, perhaps about 1 ns) plus n-1 unit steps, so it grows with n. `y0`
bypasses the block. The `Bus:` line shows the setting.

Why: at 97-100 MHz on 8 lines with `s1`, IO2 alone arrived too late, on every
pin and wire tried (AlchitryAuTests `nucleo_ospi` README, "IO2 was the slow
line"). Sampling a little later gives IO2 time, but takes hold margin from
every line, because the Au changes data on the same falling edge that `s1`
samples on. The real Au needs several ns to change its outputs, so a delay of
a few ns should still be safe for hold.

Calibration (LL `DelayBlock_Enable`, with the free-running clock on) was tried
first. At CLK 100 MHz it ended at "1 tap per period, unit 126": the line could
only just span one period of its input clock, apparently the 200 MHz kernel
clock (5 ns), not CLK. So tap 1 at unit 126 is about 5 ns. At that setting
reads timed out, and the driver then refused every later transfer (HAL error
0x10) until reset. Since then a failed transfer calls `HAL_OSPI_Abort`.

## Bring-up order

From the OCTOSPI notes:

1. Single-bit at about 10 MHz: write one register and read it back.
2. Quad, then octal, still on a slow clock.
3. Raise the clock in steps: 25, 50, 80, then 100 MHz and up.
4. Add DQS (PB2), then DTR.

## Results (2026-12-04)

8 lines unless noted, `serial_test.py -i ... --length 196` (READ and WRITE
checked). Details and failure patterns: AlchitryAuTests
`nucleo_ospi/README.md`, "Hardware test results".

| CLK        | sample shift | delay             | result                                 |
| ---------- | ------------ | ----------------- | -------------------------------------- |
| 10 MHz     | -            | `y0`              | 1, 4 and 8 lines OK                    |
| 25, 50 MHz | -            | `y0`              | OK                                     |
| 75-95 MHz  | `s1`         | `y0`              | 256/256 (90 MHz also on 4 lines)       |
| 100 MHz    | `s1`         | `y0` / `y5..y128` | 0/64 / OK                              |
| 105 MHz    | `s1`         | `y60..y120`       | OK (`y10` 25/64, `y30` 63/64)          |
| 110 MHz    | `s1`         | `y90`             | **1000/1000** (110 MB/s)               |
| 115 MHz    | `s1`         | `y110`            | 999/1000                               |
| 120 MHz    | `s1`         | `y128`            | fails: IO2 only (ringing-like pattern) |

These runs used ramp data only; random data changed the picture (next
section).

### Loopback runs with random data (2026-12-06)

`r<n>` via `loop_test.py`, 256 random bytes per transfer, 8 lines, `s1 y60`
unless noted; Br directly on the Au plus an extra GND wire twisted with
IO3:

| CLK            | bad transfers         | per transfer |
| -------------- | --------------------- | ------------ |
| 40, 50 MHz     | 0 / 100,000 each      | < 1e-5       |
| 60 MHz         | 21 / 25 (IO2)         | ~0.8         |
| 70, 75 MHz     | 101 / 1,203, 101 / 1,993 | 5e-2..8e-2 |
| 80 MHz         | 29 / 100,000          | 3e-4         |
| 85 MHz         | 3 / 100,000           | 3e-5         |
| **90, 100 MHz** | **0 / 1,000,000 each** | < 1e-6     |
| 110 MHz (`y90`) | 4 / 100,000          | 4e-5         |

At 100 MHz: `y20` and `y40` fail (1e-3, 2e-4; IO1), `y60` (2 x 1,000,000,
seeds 1 and 7), `y80` and `y100` are clean (100,000 each).

Settings to use: **`f100,l8,s1,y80`** (100 MB/s), the middle of the tested
window; 90 MHz works as well. 60-85 MHz is worse than 90-100 MHz: when 6-8
lines switch the same way, a line that does something else is read as
following them (IO0 and IO7 most), and the error rate grows with the half period between
switching and sampling, until it is gone at 50 MHz. Details: AlchitryAuTests
`nucleo_ospi/README.md`, "Loopback runs with random data".

Found on the way:

- **IO2 was the slow line** from 97 MHz up, on two Nucleo pins (PE2, PF7),
  two Au pins and new wires: probably the Nucleo's own IO2 input path. The
  delay block (`y<n>`), sampling all lines a little later, fixed it.
- **NCS glitches** at 75-90 MHz on 4 and 8 lines: on the Au, IO2 and NCS
  are a pin pair, and IO2 rising with other lines glitched NCS. Fixed on the
  Au with an NCS glitch filter.
- **After a failed transfer** the driver refused everything (HAL error
  0x10) until `HAL_OSPI_Abort`, which the firmware now calls.

The DTR follow-up, [Nucleo_OSPI_DTR](../Nucleo_OSPI_DTR), reaches 160 MB/s
with any data (80 MHz with DQS); 220 MB/s (110 MHz) only with ramp data.

## Au side

`AlchitryAuTests/nucleo_ospi`. All of its OCTOSPI pins are in bank 14 with
the clock-capable CLK pin (C45), because BUFIO only reaches its own bank. The
wiring table is in that README.
