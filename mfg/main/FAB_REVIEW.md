# Board changes to review before ordering (1 Jan 2027)

Open `boards/main/soniccam_main.kicad_pcb` in KiCad 11. Coordinates below are board millimetres.
KiCad 11.0.0-rc1 DRC: 0 errors, 0 unconnected, 0 schematic mismatches. Nothing has been fabricated.

## Look at these first
- **C32.2 is fixed.** C32 moved 0.10 mm in x, 0.05 mm in y and turned 180° (now at 90.70, 153.35; pad 1 +3V3 on the left). The old GND via at (90.25, 153.43) was replaced by a 0.45/0.2 via at (91.68, 152.85). Both C32 tracks are new.
- **U14.4** (clock buffer ground): the via is just right of the pad at (98.19, 112.18), 1.05 mm of track (an earlier fix had it 3.18 mm away). To make room, `FPGA_PDM_CLK_OUT` bends 0.45 mm to the right around the via; it was one straight track at x = 98.20 from y = 110.76 to 117.46. The +3V3 track between R41.1 and C64.1 is back on its original straight route.
- **C46.2**: a +3V3 track was rerouted; the via is now 0.45/0.2 mm. U14.4's is too.
- The new tracks were placed by a script. They pass DRC. The top layer around U14.4, C46.2 and C32.2 has been checked in the `review/*.png` renders; the other moved vias and the inner layers have not been checked by eye.

## Other changes
- Three fiducials: FID1 (45, 45), FID2 (155, 45), FID3 (45, 155). Top side only; all parts are on top.
- MK29 clearance: the PDM_CLK3 vertical segment moved 0.0036 mm.
- Fabrication files in `mfg/main/` were regenerated.

## Moved vias
| Net | From (x, y) | To (x, y) | mm | Via size |
|---|---|---|---|---|
| GND (C32.2) | 90.25, 153.43 | 91.68, 152.85 | 1.54 | 0.45 |
| +3V3 | 79.69, 151.50 | 79.14, 152.00 | 0.74 | 0.55 |
| +3V3 | 121.51, 120.15 | 122.06, 120.20 | 0.55 | 0.55 |
| GND | 107.38, 177.76 | 106.93, 177.76 | 0.45 | 0.48 |
| GND | 117.04, 159.90 | 117.44, 159.90 | 0.40 | 0.48 |
| GND (U14.4) | 97.02, 112.17 | 98.19, 112.18 | 1.17 | 0.45 |
| GND | 98.83, 145.83 | 99.68, 146.58 | 1.13 | 0.45 |
| GND | 90.20, 132.71 | 90.40, 133.56 | 0.87 | 0.48 |
| +1V2 | 99.54, 145.99 | 99.53, 145.09 | 0.90 | 0.48 |
| Net-(R23-Pad2) | 82.28, 180.00 | 83.12, 180.00 | 0.85 | 0.5 |
| +5V | 132.30, 141.14 | 132.30, 140.74 | 0.40 | 0.55 |
| +5V | 127.05, 156.90 | 127.05, 157.85 | 0.95 | 0.55 |
| I2C_SDA | 77.70, 177.00 | 77.40, 178.10 | 1.14 | 0.5 |
| PDM_D18 | 102.06, 39.47 | 102.61, 38.97 | 0.74 | 0.48 |
| PDM_D20 | 118.69, 74.68 | 119.24, 74.18 | 0.74 | 0.48 |
| PDM_D11 | 95.73, 121.34 | 95.78, 122.59 | 1.25 | 0.48 |
| FPGA_nSTATUS | 80.71, 150.40 | 80.21, 152.15 | 1.82 | 0.45 |
| Net-(U7-VPHY) | 116.39, 157.75 | 115.73, 157.65 | 0.66 | 0.5 |
| FT_RESET_N | 82.47, 155.31 | 82.33, 154.96 | 0.38 | 0.5 |
| RP_RUN | 82.71, 164.80 | 82.71, 164.15 | 0.65 | 0.5 |
| RP_RUN | 88.78, 180.00 | 89.62, 180.00 | 0.85 | 0.5 |
| LED_STAT_G | 93.88, 178.73 | 93.53, 178.58 | 0.38 | 0.5 |
| JTAG_TCK | 85.94, 141.04 | 85.79, 141.39 | 0.38 | 0.5 |
| JTAG_TDO | 85.42, 138.04 | 85.42, 138.84 | 0.80 | 0.5 |
| JTAG_TMS | 85.42, 135.50 | 85.47, 134.70 | 0.80 | 0.5 |

## Decided (1 Jan 2027)
- **Hub power strap: leave high.** U6 pin 19 (BUSJ) stays tied to +3V3, so the hub reports itself as self-powered although it runs from the USB cable. Strapping it low would limit each port to 100 mA and likely get the FT232H, RP2040 or camera refused. Accepted risk: the computer will not stop the board overdrawing a weak port. Use a USB-C port rated at least 1.5 A. On the first board, measure current on a current-limited 5 V supply; near or above 1.5 A means a separate 5 V input in the next revision.

## Still open
- Inrush current and the microphone choice need bench tests.
- 199 silkscreen lines are 0.12 mm, under the 0.15 mm fab limit. They may print faintly.
- 4 library-mismatch warnings (U11 and the three fiducials).
