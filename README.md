# EmbedKit - Embedded C Utility Library

**Author:** <Your Full Name>

## Modules
- `uart_parser.c` - Byte-driven UART frame parser (state machine, XOR checksum, inter-byte timeout).

## Build and run
    gcc -Wall -std=c99 uart_parser.c -o uart_parser
    ./uart_parser

## Design notes
- Frame: `AA | CMD | LEN | PAYLOAD (0-16) | CHECKSUM`.
- Return codes: `1` frame OK, `0` in progress, `-1` error, `-2` timeout.
- The timeout is checked before the byte enters the state machine. On `-2` the byte is
  not consumed, so the caller feeds it again.
- `LEN > 16` is rejected with `-1` to prevent a buffer overflow.
- Elapsed time uses unsigned subtraction, so a millisecond counter wraparound is handled.

## Note on Test 1
The problem statement gives the checksum of `01 03 10 20 30` as `0x22`. The XOR defined by the
protocol is actually `0x02`. Test 1 uses `0x02`, and a second run shows that `0x22` is rejected.
