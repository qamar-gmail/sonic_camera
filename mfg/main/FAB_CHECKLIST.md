# Rev 1 fab checklist: do not order until these are closed

Found by checking the board files; none is verified on a fabricated board.

- [x] Vias in pads: all 24 moved out (C32 also shifted 0.1 mm and turned 180°). See [FAB_REVIEW.md](FAB_REVIEW.md)
- [x] Add 3 global fiducials (awaiting review)
- [x] Move the via near SW2.2 (awaiting review)
- [x] Fix clearance at MK29 pad 3 (DRC passes)
- [x] Hub power strap decided: leave high (see FAB_REVIEW.md)
- [ ] Qualify inrush (~41 µF on VBUS)
- [ ] Decide the microphone: LM4H (ultrasonic response uncharacterized) or LU4H (not found in the JLCPCB library) after bench tests
- [x] Re-run `mfg/main/export.sh` and DRC (KiCad 11.0.0-rc1); **check the Gerbers by eye before ordering**

Inner-layer Gerbers (In1_Cu, In2_Cu) are present in the current zip.
