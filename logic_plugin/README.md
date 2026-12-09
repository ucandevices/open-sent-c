# SENT decoder for Saleae Logic 2

`SENT/` is a Logic 2 High Level Analyzer (HLA) that decodes SAE J2716 SENT.

For a faster decoder that reads the channel directly (no Async Serial input,
tick and nibble count found automatically) see the C++ low level analyzer in
[`SENTAnalyzer/`](SENTAnalyzer/README.md).

## Install

The same decoder is on the Logic 2 Marketplace as **SENT Protocol (SAE
J2716)** (Extensions panel → search "SENT"), published from
[saleae-sent-analyzer](https://github.com/ucandevices/saleae-sent-analyzer),
which also has the C++ analyzer with prebuilt binaries.
That version has renamed setting choices and CRC over status and data as
the default.

To use this folder instead: Logic 2 → Extensions panel → **⋮ → Load Existing Extension…** → pick
`SENT/extension.json` from this folder.  Logic 2 keeps a path to the folder,
so edits to `SENT.py` take effect after **Reload** in the Extensions panel.

## Use

1. Capture the SENT line at **10 MS/s or more** (24 MS/s on a Logic 8 works).
   At 500 kS/s the 2 µs sample step is 2/3 of a 3 µs tick and many nibbles
   round to the wrong value.
2. Add **Async Serial** on the SENT channel, bit rate **1 000 000**, other
   settings standard.  The serial bytes are meaningless; the HLA only uses
   the time of each frame, which is the SENT falling edge.  Rule for other
   ticks: 10 bit times must be shorter than 12 ticks (1 Mbit/s is fine down
   to a 1 µs tick).  Extra frames on the same pulse are filtered out.
   Measured with a 3 µs tick: 500 k – 4 Mbit/s decode every message;
   115 200 and 250 000 miss edges and every row is `ERR`.
   **Simple Parallel** works too: Clock = SENT channel, Clock State =
   falling edge, D0 = any other channel.
3. Add **SENT Protocol (SAE J2716)** with that analyzer as input.

| Setting          | Meaning |
|------------------|---------|
| CRC covers       | `DATA_ONLY` or `STATUS_AND_DATA` |
| CRC type         | `0x03 (APR2016)` J2716 recommended; `0x05 (legacy)` seed 5, a field variant some sensors use; `J2716 legacy CRC (FEB2008)` the old standard CRC |
| Show             | `Messages`: one frame per SENT message (fast). `Messages and nibbles`: sync, status, data, CRC and pause frames (about 10× more frames, slower) |
| Data nibbles     | 1–8 |
| Tick period [us] | nominal tick; the real tick is measured from each sync (±35 % accepted) |

Frame types: `sent` (CRC good), `crc_error` (received and calculated CRC),
`error` (bad interval, or a message cut short), and in the nibble view
`sync`, `nibble`, `bad_crc`, `pause`.  The data table shows `status`,
`data` (hex, first nibble first), `crc`, `tick_us`; in the nibble view the
whole message is on the `sync` row.

## Why it is written this way

* Logic 2 can freeze when an HLA returns frames that overlap (Saleae:
  "cases we do not support, and can cause rendering issues").  Every frame
  here starts at or after the end of the previous one.
  The previous version returned a message frame on top of its nibble
  frames; in Logic 2.4.44 that stalled the analyzer for good (no result
  after 180 s on a 2 s capture), and it finished in 1.8 s with that one
  frame removed.
* Each HLA frame costs Logic 2 far more than the Python that makes it, so
  the default view returns one frame per message instead of ten.
* Settings are read once in `__init__`, not on every edge.
* Pause pulses of any length (12–768 ticks) are handled, also ones as long
  as a sync pulse.

## Tests

    python test_sent_hla.py            # tests + benchmark
    python -m pytest test_sent_hla.py  # tests only

The tests run `SENT/SENT.py` against a stub of Logic's `saleae.analyzers`
with generated SENT edges (all nibble counts and CRC types, pause pulses,
jitter, extra Async Serial frames, noise) and check that frames never
overlap.  `test_sent_csv.py` and `decode_sent_sal.py` are the older
stand-alone decoders for `digital.csv` / `.sal` files.
