# RS-485 test FW, ETH32POE DIN module WIFI (ADM2587E)

UART0 is shared by USB and RS-485. HW switches U6/U7 are controlled by USB plug detect (GPI36):

| USB | UART0 | LED/logs |
|---|---|---|
| plugged | CP2104 console 115200, Enter prints status and IP | RS-485 is disconnected from the CPU |
| unplugged | RS-485 | nothing is logged to the bus, control over ethernet only |

So **power the module from PoE/DC and unplug USB** before an RS-485 test.

## Flash
    ./flash.sh /dev/ttyUSB0     # first time, over USB
    ./flash.sh 192.168.1.24     # later, over ethernet

DHCP, name `din485-XXXX.local` (last 4 digits of the ethernet MAC).

Prebuilt images are in `firmware/`: `*-usb-0x0.bin` for esptool at address 0x0, `*-ota.bin` for the web page of a running module.

## Wiring
RS-485 is on J7 (RJ45): pin 7 = 485+, pin 8 = 485-, shield = GND_ISO. Connect 7-7, 8-8, shield-shield.
**J7 also carries +24V (pins 1, 3, 5) and open collectors (2, 4, 6). Never plug it into an ethernet port.**
120R termination is fitted on every module (R1), right for exactly two modules. Bias R57/R58 is not fitted.

## Test
    ./rs485_test.py A B              # 1200 Bd - 2 MBd, both directions + ping, about 1 minute
    ./rs485_test.py A B --patterns   # 55 / 00 / FF / PRBS
    ./rs485_test.py A B --margin     # tolerance to baud mismatch
    ./rs485_test.py A B --noise      # idle bus, garbage on the bus while A boots
    ./rs485_test.py A /dev/ttyUSB0   # self-test of one module, PC is B (not the RS-485 driver)

ADM2587E is specified up to 500 kbit/s, higher speeds are informative and do not affect PASS/FAIL.

Measured results: [results/README.md](results/README.md), HTML report `results/report.html`, Czech `results/report-cs.html` (`./make_report.py`).

## HTTP API
| | |
|---|---|
| `/` | simple web page |
| `/status` `/stats` `/reset` | state, counters, clear counters |
| `/cfg?baud=&parity=8N1&echo=1&force=0` | UART setup, `force=1` runs test frames over USB |
| `/tx?n=&len=&pat=&gap=` | send frames, pat 0 PRBS, 1 = 55, 2 = 00, 3 = FF, gap in us |
| `/ping?n=&len=&timeout=` | request/response, RTT is measured from the end of the request |
| `/wifi` | WiFi scan |
| `/de` | detects an external pull-up / pull-down on DE (GPIO16) |
| `/reboot?mode=` | `clean` (default), `sw` = DE left on RTS (sends boot log to the bus), `deep` = full GPIO reset |
| `/update` | OTA (POST) |

Frame: `A5 5A type pat seq16 len16 payload crc16`, little endian, Modbus CRC from `type` on.
