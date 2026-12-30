# Results 2026-12-30
Modules din485-39bb (A) and din485-39d3 (B), 0.5 m cable, 13 V supply, 120R at both ends, FW 20261230.

- 1200 Bd - 1 MBd: no errors in both directions. Long run 115200 + 500000: 7.9 Mbit, BER < 4e-7.
- First errors at 1.2 MBd (about 1 % of frames), nothing passes from 1.6 MBd. ADM2587E limit is 500 kbit/s.
- Patterns 55/00/FF/PRBS at 115200 and 500000: no errors.
- Baud mismatch at 115200: -4 % to +5 % (end of the tested range) without errors.
- Idle bus: 0 bytes in 5 s.
- **Reboot of either module puts 303 bytes of the ESP32 boot log on the bus** (GPIO16 = DE has no pull-down).
