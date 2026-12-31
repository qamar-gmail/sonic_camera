# Rev 1 fab checklist: do not order until these are closed

Found by checking the board files; none is verified on a fabricated board.

- [ ] Fill/cap or move 24 vias whose centre is inside a non-thermal SMD pad: SW1.1, SW2.1, C5.1, C6.2, C32.2, C46.1, C46.2, R24.2, R29.1, R30.2, FB1.2, U1.144, U5.1, U6.20, U11.15, U14.4, Y1.2, Y3.4, J3.3, J4.1, J4.3, J4.5, MK37.1, MK41.1
- [ ] Add 3 global fiducials (there are none)
- [ ] Move the via near SW2.2 (0.052 mm from the LED_STAT_G via; reported in upstream issue #4, not re-checked)
- [ ] Fix clearance at MK29 pad 3: 0.1379 mm vs 0.14 mm rule, net /PDM_CLK3 (KiCad 11.0.0-rc1 DRC)
- [ ] Correct the hub power strap (set self-powered, runs from VBUS) and qualify inrush (~41 µF on VBUS)
- [ ] Decide the microphone: LM4H (ultrasonic response uncharacterized) or LU4H (not found in the JLCPCB library) after bench tests
- [ ] Re-run `mfg/main/export.sh` and DRC, then re-check the Gerbers

Inner-layer Gerbers (In1_Cu, In2_Cu) are present in the current zip.
