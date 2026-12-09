# SENT low level analyzer for Saleae Logic 2

A C++ analyzer (Saleae Analyzer SDK) that decodes SAE J2716 SENT straight
from the digital channel: no Async Serial or other input analyzer needed.
It finds the tick and the number of data nibbles by itself.

## Download

Prebuilt `SentAnalyzer.dll` (Windows x64) and `libSentAnalyzer.so` (Linux x64)
are attached to the
[latest release](https://github.com/ucandevices/saleae-sent-analyzer/releases/latest)
of [saleae-sent-analyzer](https://github.com/ucandevices/saleae-sent-analyzer),
which is where this analyzer is maintained together with the Marketplace
extension.  Put the file in a folder of its own and see Install below.
On macOS, build it from source.

## Build (Windows)

Needs Visual Studio 2022 or its Build Tools with the C++ workload, and git
(CMake fetches the Saleae Analyzer SDK on the first build).

    build_windows.bat

The result is `build\Analyzers\SentAnalyzer.dll`.  On Linux/macOS:
`cmake -S . -B build && cmake --build build` (gives `libSentAnalyzer.so` /
`.dylib` in `build/Analyzers`).

## Install

Logic 2 → Preferences → **Custom Low Level Analyzers** → select the
`build\Analyzers` folder → restart Logic 2.  Logic loads analyzers only at
start-up, and it keeps the DLL open: close Logic before rebuilding.

## Use

Add the **SENT (SAE J2716)** analyzer and pick the SENT channel.  Sample at
10 MS/s or more (4 samples per tick is the minimum; 24 MS/s is fine).

| Setting      | Default | |
|--------------|---------|---|
| Tick period  | Auto    | Auto finds the tick from two messages with syncs of the same length, then follows each sync.  A fixed value accepts syncs within ±35 % of 56 ticks.  Either way the tick is measured again from every sync. |
| Data nibbles | Auto    | Auto counts the nibbles of each message.  A pause pulse as short as a nibble (12–27 ticks) is told apart with the CRC. |
| CRC covers   | Status and data nibbles | `Data nibbles only` is the SAE J2716 rule and the SENTToUSB board default. |
| CRC type     | 0x03 (J2716 APR2016) | `0x05 (field variant)`, `J2716 legacy (FEB2008)` |
| Show         | Messages | `Messages and nibbles` adds sync, status, data, CRC and pause frames |

Frames (data table `type`): `message`, `crc_error`, `error`, and in the
nibble view `sync`, `nibble`, `bad_crc`, `pause`.  Columns: `status`,
`data` (hex, first nibble first), `crc`, `crc_calc` (when wrong),
`nibbles`, `tick_us`; nibble frames have `field` (`S`, `D1`…, `CRC`) and
`value`; pauses `ticks`; errors `error`.  The CSV export (analyzer menu →
Export) has the same fields.  High level analyzers can use these frames as
input.

Frames never overlap and come out in time order (overlapping frames can
stall Logic 2).  Glitches are dropped: low pulses shorter than 2 ticks, and
a falling edge less than 8 ticks after the previous one.

Limits:
* In Auto nibble mode a message is complete when the next pulse shows where
  it ends.  Once the count is known, a message with a good CRC is shown at
  its last edge; a message with a CRC error waits for the next pulse, so
  the very last message of a capture is not shown if its CRC is wrong.
* In Auto tick mode decoding starts once two messages have been seen; the
  edges before that are decoded again, so nothing is lost.  After an idle
  gap longer than 768 ticks, or after 48 pulses without a valid message,
  the tick is searched again (a different sensor on the same channel is
  picked up).

## Tests

The decoder (`src/SentDecoder.cpp`) has no SDK dependency.
`test/test_sent_lla.py` runs it through `test/sent_decode_cli` with the
signal generators of `../test_sent_hla.py`: all nibble counts and CRC types,
manual and auto settings, pause pulses of 12–768 ticks, constant frame
length, ticks 0.5–90 µs at 1–100 MS/s, jitter and clock drift, glitches,
noise, a change of sensor format after an idle gap, and the 500 kS/s
capture `../digital.csv`.

    # WSL / Linux (builds the test program with g++)
    python3 test/test_sent_lla.py

    # Windows, after build_windows.bat
    set SENT_CLI=build\sent_decode_cli.exe
    python test\test_sent_lla.py

Decoding 20 000 messages takes about 2 ms.  In Logic 2.4.44 on SENTToUSB
captures (3 µs tick, 6 nibbles, 24 MS/s): 2 s / 1 484 messages in 0.3 s,
10 s / 6 991 messages in 1.1 s (nibble view 3.1 s), all decoded.
