# SonicCam-64 status, 1 Jan 2027

## Bottom line
The planned software is written and passes its tests. The FPGA bitstream is built and meets timing.
**Nothing has run on a real board, camera or phone.**

## Where the code is
- Folder `~/SonicCam-64`, branch `phase-work`.
- Pushed to your fork `qamar-gmail/sonic_camera` (remote `fork`). `origin` is the original author's repo.

## Done
| Area | Result |
|---|---|
| Mic-pair order | Fix merged, simulated, in the new bitstream |
| FPGA filter | CIC + half-band FIR. 7,479/10,320 logic elements, 38/46 memory blocks, worst setup slack 1.10 ns |
| USB buffer | Fixed a feedback loop in the original "full" signal |
| Web app and host | Record/replay, shared beamformer, setup/health screen, presets, listen mode, survey report, calibration, camera alignment, discharge/bearing/panorama |
| Android | All in-band bins, 50% overlap, APK built (`android/SonicCam64.apk`, debug-signed) |
| Firmware | Calibration storage, command handling |
| Docs | README, fab checklist, draft license request |
| Tools installed | KiCad 11.0.0-rc1, Icarus 12.0, Quartus Lite 25.1std (`~/altera_lite`) |

Last test run: 47 Python and FPGA tests and the Android host test passed.

## Pending on you
In this order:

1. **Say whether you have an assembled board.** Most remaining work depends on it. If not, place a prototype order only, about 5 boards (see `mfg/main/FAB_CHECKLIST.md`).
2. **With a board, load it:**
   ```bash
   mpremote connect /dev/ttyACM0 fs cp fw/rp2040/main.py :main.py
   mpremote connect /dev/ttyACM0 fs cp fpga/output_files/soniccam.rbf :soniccam.rbf
   mpremote connect /dev/ttyACM0 reset
   python host/soniccam_bringup.py --port /dev/ttyACM0 --mode 2   # data link test
   ```
3. **Bench tests** (need a 40 kHz source):
   - All 64 mics alive.
   - Source 20 degrees left, then up: the peak must follow.
   - 20-80 kHz sweep: decide whether to keep the LM4H mic.
   - Run calibration and camera alignment in the web app.
   - 10 minutes of audio and video with no dropped frames.
4. **Install the APK** on a phone and check frame rate and USB.
5. **Send the license request** (`UPSTREAM_REQUEST.md`). The repo has no license, so don't publish a release without one.
6. **Decide:** whether to open a pull request upstream.
7. Optional: delete `~/Downloads/quartus-25.1` (2.4 GB of installer files).

## Pending on Claude
Nothing is running. These can start when you ask; no board needed:

| Task | Note |
|---|---|
| Board layout | Fixed and committed. Your review remains: `mfg/main/FAB_REVIEW.md` |
| Hub power strap | Decided 1 Jan 2027: leave high (self-powered). Use a USB-C port rated 1.5 A or more; measure current on the first board |
| Re-check the web app in a browser | Last label edit not re-checked; some requests stalled under heavy load |
| Android squelch | A single pure tone in a wide band can show no heatmap |
| Open a pull request upstream | On your word |

After your bench tests: fix what they find, tune thresholds, make the mic choice in the BOM.

## Blocked or deferred
| Item | Needs |
|---|---|
| Leak size in L/min and cost | Reference orifices for calibration |
| Cost reductions | The mic decision and fresh JLCPCB quotes |
| Self-test transmitter | A board redesign |

## Risks
- The LM4H mic's response at 40 kHz is unknown. This is the largest technical risk.
- All accuracy figures come from simulation.
- Timing was met with Quartus 25.1std; the plan named 21.1.1.
