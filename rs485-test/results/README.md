# Results 2026-12-30
Modules din485-39bb (A) and din485-39d3 (B), 0.5 m cable, 13 V supply, 120R at both ends, FW 20261230.

- 1200 Bd - 1 MBd: no errors in both directions. Long run 115200 + 500000: 7.9 Mbit, BER < 4e-7.
- First errors at 1.2 MBd (about 1 % of frames), nothing passes from 1.6 MBd. ADM2587E limit is 500 kbit/s.
- Patterns 55/00/FF/PRBS at 115200 and 500000: no errors.
- Baud mismatch at 115200: -4 % to +5 % (end of the tested range) without errors.
- Idle bus: 0 bytes in 5 s.
- Boot log on the bus (FW 20261230b). Bytes received by the other module after a reboot:

| | sw | clean | deep |
|---|---|---|---|
| 39bb, no resistor on DE | 303 | 0 | 0 |
| 39d3, pull-down on DE | 303 | 0 | 0 |

The 303 bytes were caused by the test FW, not by the missing pull-down: a software reset keeps DE routed
to UART RTS, which goes high when the UART is reset. Fix in FW: release DE (`deRelease()`) before `ESP.restart()`.
`deep` = wake from deep sleep, resets GPIO.
Real power-on of 39bb (no resistor), once: 0 bytes received by 39d3 (listening at 115200). Power-on of 39d3 not tested.

## 15 m cable (UTP Cat 5e), FW 20261230b
- 1200 Bd - 1.1 MBd: no errors in both directions. Long run 115200 + 500000: 7.9 Mbit, BER < 4e-7.
- First errors at 1.2 MBd, nothing passes from 1.6 MBd. Same as with 0.5 m.
- Patterns: no errors. Baud mismatch at 115200: -4 % to +5 % without errors.
- The first sweep attempt was aborted by one HTTP timeout to module A (it did not reboot); the repeated sweep is the one stored.

HTML report: `report.html` (English) and `report-cs.html` (Czech), built from the CSV files by `../make_report.py`.
