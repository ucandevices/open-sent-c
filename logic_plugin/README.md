# Saleae Logic 2 SENT decoders

The Logic 2 decoders are maintained in
[saleae-sent-analyzer](https://github.com/ucandevices/saleae-sent-analyzer):

- **SENT Protocol (SAE J2716)**: Python extension on the Logic 2
  Marketplace (Extensions panel → search "SENT").
- **SENT (SAE J2716)**: C++ low level analyzer that reads the SENT channel
  directly and finds the tick and the data nibble count by itself. Prebuilt
  Windows and Linux binaries are in its
  [releases](https://github.com/ucandevices/saleae-sent-analyzer/releases/latest).

## Standalone tools in this folder

- `decode_sent_sal.py` decodes a Logic 2 `.sal` capture without Logic 2.
- `test_sent_csv.py` decodes `digital.csv`, a 500 kS/s MLX90377 capture
  exported from Logic 2.
