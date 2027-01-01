# SonicCam-64: next release plan (31 Dec 2026)

Base: `ad686fb` (upstream `jlcjak/sonic_camera`). Sections 3-9 are the original proposal.

## Status (31 Dec 2026, branch `phase-work`)

Software checks only: **nothing has run on hardware**. 45 Python/RTL tests and the Android host test pass. All committed on `phase-work`, not pushed.

| Item | State |
|---|---|
| 0.1, 0.2 pair order | Merged; testbench passes; bitstream **rebuilt** with Quartus Lite 25.1std (plan named 21.1.1): 0 timing violations. 64 mics alive and test pattern need a board |
| 0.3 mic test | Open, needs board |
| 0.4, 0.5 | License request drafted (`UPSTREAM_REQUEST.md`, not sent); order warnings added |
| 1.x, 2.1b, 2.3-2.6, Phase 3 | Done; checked in software. Timing targets (e.g. plug-in to live <10 s) not measured |
| 2.1 FPGA filter | Built: 7,479/10,320 LEs, 38/46 M9K, 4 multipliers (18-bit), timing met (worst setup slack 1.10 ns). Also fixed a combinational loop in the USB FIFO full flag. Untested on hardware |
| 2.2 calibration, 2.7 camera alignment | Code and web flows done, synthetic data only |
| Phase 4 | All rows implemented, including PRPD, bearing and panorama; synthetic data only. Leak L/min and cost not done (needs reference orifices) |
| Android | All in-band bins, 50% overlap, APK builds; never installed or run on a phone. `CIC_R` is now 16 to match the new `.rbf` |
| Phase 5 | `mfg/main/FAB_CHECKLIST.md` only; board files unchanged |

## 1. Short version

Fix correctness before adding features. The likely mic-pair swap, the unproven mic part at 40 kHz and the CIC filter droop limit everything built on top.

| Release | Theme | Board respin |
|---|---|---|
| **v1.1 "Trust it"** | Correct map, calibration, replay and tests | No |
| **v1.2 "Use it"** | Survey workflow, reports, listen-to-ultrasound, leak grading | No |
| **v2.0 "Build it cheaply and reliably"** | Fab fixes, mic choice, BOM trim, self-test transmitter | Yes |

## 2. Requirements (as understood)

Better user experience, lower cost, more features, better accuracy, creative ideas. Constraints assumed: keep it open-source and local (no cloud), one USB-C cable, ~\$100 core target.

**Questions that change the plan:**
1. Do you have an assembled board? Without one, only Phase 0 (desk items), Phase 1 and the software in Phases 3-4 can proceed, and none of it can be called hardware-verified.
2. Is this a private fork or an upstream contribution? The repo has **no LICENSE file**, so redistributing a release needs the author's permission.
3. Main use: air leaks, partial discharge, mechanical faults, or audible noise? This sets the order of Phase 4.

## 3. Findings

"Checked" = I reproduced it on this checkout. "Computed" = simulation or arithmetic, not a hardware measurement. "Reported" = from an issue or the docs, not reproduced.

### Accuracy

| # | Finding | Evidence |
|---|---|---|
| A1 | L/R mics of each pair appear swapped in PDM capture (issue #2, fix in open PR #3; `.rbf` not rebuilt, not hardware tested) | Reported. Effect computed at 40 kHz: **a 0° source looks perfect**, off-axis peaks mostly lose 5-9 dB and only some move far (e.g. a 10° source to (-52°, -20°) in the far-field model; position depends on distance) |
| A2 | Fitted mic SPH0641**LM**4H-1 has no ultrasonic mode or ultrasonic response curve in its datasheet; SPH0641**LU**4H-1 does (to 80 kHz) (issue #1) | Checked in both datasheets. Real 40 kHz response of LM4H: unknown |
| A3 | 3rd-order CIC, no compensation or half-band: -7.9 dB at 40 kHz, -11.7 dB at 48 kHz; 56 kHz aliases onto 40 kHz at only -16.7 dB | Computed |
| A4 | No per-mic gain/phase calibration | Checked in `host/`, `android/` |
| A5 | Only 20 (web) / 16 (Android) FFT bins and at most 8 / 6 non-overlapped blocks are used; the rest of the data is dropped | Checked |
| A6 | Speed of sound read once at startup (web); focus distance is a manual slider | Checked |
| A7 | Displayed dB uses `10/sqrt(nu)` scaling and is not sound pressure level | Checked |
| A8 | Assembly guide §1 claims >13 dB peak-to-sidelobe; uniform far-field result is about **8.5 dB** (within ±45°, 10-40 kHz). The assembly guide §8 agrees with 8.5 | Computed |
| A9 | Beamwidth -3 dB: 2.9×3.4° @40 kHz, 5.7×6.9° @20 kHz, 11.5×14.4° @10 kHz | Computed |
| OK | Software mic coordinates match PCB footprint positions to 0.000 mm (Y flipped) | Checked |

### Hardware / manufacturing

| Finding | Evidence |
|---|---|
| 24 SMD pads have an open via centre inside (U6.20, U11.15, U1.144, mics MK37/41, others) | Checked |
| No fiducials | Checked |
| Inner-layer Gerbers: `In1_Cu`/`In2_Cu` **are** in the current zip, so that part of issue #4 did not reproduce | Checked |
| SW2.2 is 0.052 mm from the LED_STAT_G via | Reported (#4) |
| KiCad 11.0.0-rc1: ERC 0; DRC 0 unconnected, 1 clearance (0.1379 vs 0.14 mm, PDM_CLK3 to MK29), 199 line-width, 6 cosmetic/library. Shipped report shows 0 errors | Checked (RC build, may differ from the author's) |
| Hub is strapped self-powered but runs from VBUS; inrush unqualified | Reported (assembly guide §8) |

### Market

Commercial imagers sell the *workflow*: Fluke ii905 estimates leak size and cost on the device; ii915 adds partial-discharge classification and a mechanical mode, up to 100 kHz; HIKMICRO AI56 (64 mics) advertises live leak rate and cost. SonicCam's edge is price, raw 64-channel data and openness. Do not claim parity on range or quantification until measured.

## 4. Phases

Complexity: L / M / H. **HW** = needs a board or bench gear.

### Phase 0: go/no-go (do first)

| Task | Detail | Done when | Cx |
|---|---|---|---|
| 0.1 Verify pair order | Run PR #3 testbench (`iverilog`); **HW:** ultrasonic source 20° left, then up; or scope DATA against CLK on one pair | Peak within one beamwidth at ±10° and ±20°, both axes | L |
| 0.2 Rebuild bitstream | Merge PR #3, Quartus Lite 21.1.1, commit `.rbf` | 0 timing violations, 64 mics alive, test pattern bit-exact | L |
| 0.3 Mic characterisation (**HW**) | 20-80 kHz sweep, LM4H vs a few LU4H reflowed on one board; SNR, phase spread | Written decision: keep LM4H or move to LU4H | M |
| 0.4 License | Ask upstream (suggest CERN-OHL-P/S for hardware, MIT/Apache-2.0 for code) | LICENSE present | L |
| 0.5 Block bad orders | README warning until 0.1-0.3 and Phase 5 fab fixes land | Warning visible | L |

### Phase 1: foundation (software only)

| Task | Detail | Done when | Cx |
|---|---|---|---|
| 1.1 Record / replay | Save raw frames + metadata (c, gain, geometry) to `.npz`; export Acoular HDF5; `--replay file` in web app | Full UI runs with no hardware | L |
| 1.2 Synthetic source generator + tests | Known direction in, peak direction out; includes swapped-pair regression | `pytest` fails if geometry, sign or pairing breaks | L |
| 1.3 One DSP module | Web, live and bring-up import one Python beamformer; geometry generated from the XML into the Android C header | Three Python copies become one; one geometry source | M |

### Phase 2: accuracy

| Task | Detail | Done when | Cx | Needs |
|---|---|---|---|---|
| 2.1 FPGA filter | CIC R=16 to 192 kS/s, then half-band FIR ÷2 (guide models 63 taps). LEs now 71%, M9K 32%: time-share multipliers | ±0.5 dB to 40 kHz, ≥50 dB alias rejection into the passband, meets timing | H | 0.2 |
| 2.1b Interim | Host-side droop correction per bin (fixes level, not aliasing) | Flat on synthetic tones | L | 1.3 |
| 2.2 Calibration wizard (**HW**) | One source at known positions; solve per-mic complex gain per band; store on RP2040 flash; flag bad mics | Phase residual <10° at 40 kHz; sidelobes within 1 dB of simulation | M | 0.1 |
| 2.3 Use more data | All in-band bins (or weighted sub-bands), 50% overlap, diagonal removal, running CSM | Better weak-source detection on recordings; ≥15 fps | M | 1.1 |
| 2.4 Honest levels | Standard functional-beamforming dB; dBFS to SPL offset + mic response curve; label "uncalibrated" until referenced | Within ±3 dB of a reference meter (**HW**) | M | 0.3 |
| 2.5 Live c and range | Poll SHT40 every few seconds; auto-focus by sweeping distance for maximum peak | Distance error <15% at 0.5-3 m (**HW**) | L |  |
| 2.6 Sharper maps | CLEAN-SC as an on-demand "analyse" button on frozen frames | Resolves two sources that DAS merges, in simulation | M | 1.2 |
| 2.7 Camera alignment | Lens intrinsic calibration + fixed pose, replacing click homography (keep it as fallback) | Overlay error <2° across the frame | M |  |

### Phase 3: user experience

| Task | Detail | Done when | Cx |
|---|---|---|---|
| 3.1 One command start | `soniccam` entry point: find FT232H, RP2040, camera; replace per-call `mpremote` subprocess with a persistent serial link; udev file | Plug in to live view <10 s, no port flags | M |
| 3.2 Setup/health screen | Dead mics on the array drawing, FIFO overruns, sequence gaps, clock, temperature, plain-language fix hints | A blocked port or unplugged cable is named on screen | L |
| 3.3 Task presets | "Air leak", "Electrical discharge", "Bearing", "Noise": band, dynamic range, squelch together | One tap per job | L |
| 3.4 Spectrum-first control | Live spectrogram, drag to pick the band, "auto band" by strongest coherent peak | No numeric sliders needed for normal use | M |
| 3.5 Freeze and capture (web) | Freeze, scrub last 10 s, snapshot, clip (Android already has Snap and Rec) | Parity across web and Android | M |
| 3.6 Safety of the server | Keep localhost default; with `--host`, require a token and check Origin on POST | Unauthenticated remote request is refused | L |

### Phase 4: features

Ordered by value for effort.

| Feature | What it does | Honest limit | Cx |
|---|---|---|---|
| **Listen mode** ("acoustic flashlight") | Tap a point; beam-steered audio shifted to the audible range | Cheapest wow feature, host only | L |
| **Survey report** | Tag leaks with photo, map, spectrum, location note; export one HTML/CSV file | None | M |
| **Leak grade, then estimate** | First relative grade (small/medium/large) from distance-corrected level; later L/min and cost | Needs reference orifices and calibration; show error band, never a bare number (**HW**) | H |
| **Persistent-source hunt** | Long integration and max-hold to pull weak steady leaks out of factory noise | Slow to update | L |
| **Discharge pattern (PRPD)** | Plot pulse amplitude against mains phase, phase from 50/60 Hz periodicity in the envelope | Relative phase only; not a safety or certification tool | H |
| **Bearing / rotating mode** | Envelope spectrum of the steered beam | Screening, not diagnosis | M |
| **Acoustic panorama** | Pan the camera, stitch heatmaps over the video | Stretch; needs tracking | H |

Deferred: ML source classifier (no labelled data yet; 1.1 recordings start the dataset), two-unit stereo, cloud sync, iOS.

### Phase 5: v2.0 board and cost

**Fab fixes (must):** fill/cap or move the 24 via-in-pad vias; add 3 global fiducials; move SW2 via; fix the clearance near MK29; correct hub power strap, limit inrush; re-run `mfg/main/export.sh`.

**Mic decision (from 0.3):** this is the real cost/accuracy trade.

| Option | 64 mics | Note |
|---|---:|---|
| Keep LM4H | \$32 (BOM) | Only if 0.3 shows a usable, consistent 40 kHz response |
| LU4H | about \$103-206 (\$1.61-3.22 each, aggregator listings, unverified) | Characterised ultrasonic. **Not in the JLCPCB library** (searched): global sourcing or consignment. Datasheet forbids powering up or waking straight into ultrasonic mode, so the FPGA must start at a standard-mode clock and then switch |
| MSM261DDB019 | about \$14 | Audio band only (per assembly guide) |

LU4H would push the core build from ~\$100 to roughly \$170-275. Offering two BOM variants (audio-cheap, ultrasonic) may be the right answer. Confirm footprint and pinout before assuming drop-in.

**Savings** (estimates; re-quote before committing):

| Change | Saves per board | Risk |
|---|---|---|
| Move parts to Basic/preferred equivalents (about 20 Extended types; the fee is per type per order) | up to ~\$12 at 5 boards | Low; check current fee |
| Order 10-30 instead of 5 | fee and setup spread | Cash up front |
| Drop CDCLVC1108, drive 8 clock branches from FPGA pins | ~\$1.7 | Skew/jitter: simulate and scope first |
| W25Q128 to W25Q32 | ~\$0.8 | None if files fit (bitstream is 368 KB) |
| JTAG header and Qwiic unpopulated | ~\$0.2 | Debug convenience |
| FDM instead of MJF case (already designed) | ~\$39 | Acoustic effect: measure |

Rejected: EP4CE6 (design already uses 7,316 LEs; EP4CE6 has 6,272). Study only, for v3: replacing FPGA + FT232H + RP2040 with a cheaper FPGA/USB-HS part. FPGA and FTDI are ~\$23 of \$62, but it is a full redesign.

**Creative addition:** a ~\$0.5 40 kHz transmitter on a spare GPIO with a driver. Gives power-on self-test (catches swapped or dead mics), field calibration check, and echo ranging for auto-focus. EXT_TRIG currently reaches only the FPGA and RP2040 (no connector), so this needs the respin. Verify transducer pattern and crosstalk.

Also: longer FIFO (now 16 KB, about 1.3 ms at 96 kS/s) if host testing shows overruns. That one is gateware only.

## 5. Order and dependencies

```
0.1 -> 0.2 -> 2.1, 2.2
0.3 -----------> Phase 5 mic choice, 2.4
1.1 -> 1.2 -> 1.3 -> 2.3, 2.6 -> Phase 4
Phase 3 can run beside Phase 2
```

**v1.1** = Phase 0, 1, 2.1b-2.5, 3.1-3.2 (2.1 if timing closes, else v1.2). **v1.2** = rest of 2 and 3, Phase 4 top four. **v2.0** = Phase 5.

## 6. Files affected

| Area | Files |
|---|---|
| Gateware | `fpga/soniccam_top.v`, `soniccam.sdc`, `tests/`, `output_files/soniccam.rbf` |
| Host | `host/soniccam_web.py`, `soniccam_live.py`, `soniccam_bringup.py`, new `host/dsp.py`, `host/tests/` |
| Android | `android/jni/soniccam_native.c`, `MainActivity.java`; `build_apk.sh` needs a documented NDK setup (expects `/tmp/android_ndk`) |
| Firmware | `fw/rp2040/main.py` (calibration storage, serial service) |
| Hardware | `boards/main/*`, `mfg/main/*`, `mech/`, `docs/` |

## 7. Validation

```bash
(cd fpga && iverilog -g2012 -s pdm_order_tb -o /tmp/pdm_order.vvp soniccam_top.v tests/pdm_order_tb.sv && vvp /tmp/pdm_order.vvp)  # after PR #3
python -m pytest host/tests                                  # to be written in 1.2
python host/soniccam_bringup.py --port /dev/ttyACM0 --mode 2 # HW: link test
python host/soniccam_web.py --replay capture.npz             # to be written in 1.1
kicad-cli pcb drc boards/main/soniccam_main.kicad_pcb        # KiCad 10.99+/11
```

Release gate (**HW**): 40 kHz source surveyed at 1-2 m, five positions within one beamwidth; two sources separated; 10 minutes audio + video with 0 sequence gaps and 0 overruns.

## 8. Risks

| Level | Risk | Mitigation |
|---|---|---|
| High | No hardware available, so nothing acoustic can be verified | Answer question 1; mark releases "simulation only" |
| High | LM4H is poor at 40 kHz | 0.3 before any ultrasonic feature claim |
| High | No license: fork or release not permitted | 0.4 |
| Medium | FIR does not fit or fails timing | Fewer taps; host droop correction (2.1b) |
| Medium | Leak L/min or PD readings mislead users | Grades and error bands; state not certified |
| Medium | Android DSP drifts from Python | Shared test vectors from 1.2 |
| Medium | High-pressure air and electrical discharge testing | Regulated air, eye protection; never create discharge on mains equipment |
| Low | UVC camera variants differ | Test list of known modules |

## 9. Sources

- Issues and PR: https://github.com/jlcjak/sonic_camera/issues (#1, #2, #4), PR #3
- LM4H datasheet: https://www.mouser.com/datasheet/2/218/SPH0641LM4H-1-952032.pdf
- LU4H datasheet: https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/930/SPH0641LU4H-1.PDF
- LU4H pricing: https://octopart.com/part/knowles/SPH0641LU4H-1, https://www.findchips.com/search/sph0641lu4h-1
- JLCPCB library: https://jlcpcb.com/parts/componentSearch?searchTxt=SPH0641LU4H
- Fluke: https://www.fluke.com/en-us/product/industrial-imaging/fluke-ii915, leak quantification note https://media.fluke.com/59fd1d6c-cae7-484c-b744-b106007618af_original%20file.pdf
- HIKMICRO AI56: https://webassets.hikmicrotech.com/global/asset/35e1e7662d524f64a560a1da218e124d.pdf
- BOM and budgets: `docs/ASSEMBLY_AND_BRINGUP.md`, `mfg/main/soniccam_main_bom.csv`

Not done: no hardware tests, no Quartus build, no fresh JLCPCB quote (prices did not render), competitor specs taken from search summaries.
