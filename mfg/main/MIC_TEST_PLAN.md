# Microphone bench test: LM4H vs LU4H

Goal: pick the part for the 64-mic order. Nothing here has been run yet.

## Clock facts (from the Knowles datasheets; re-check the current revision)
| | LM4H | LU4H |
|---|---|---|
| Mode at 3.072 MHz (the board's clock) | standard (3.072-4.8 MHz) | ultrasonic (3.072-4.8 MHz) |
| Ultrasonic response | not specified | specified |
| Duty cycle above 2.4 MHz | 48-52 % | 48-52 % |

The LU4H datasheet says not to power up into ultrasonic mode. The FPGA starts straight at 3.072 MHz, so choosing LU4H also needs an RTL change (start slower, then switch) and a retest.

## Parts
- 3 samples of each on identical breakouts (bottom port: drill the same hole size as the main board). Check both footprints against their datasheets.
- Raspberry Pi Pico: 3.3 V supply, PDM clock and capture. SELECT tied low, short wires, 100 nF at the mic.
- Sources: a 40 kHz ultrasonic transmitter, and a tweeter that reaches at least 32 kHz.

## Setup
- Pico system clock 153.6 MHz, divided by 50 = 3.072 MHz. PIO + DMA stores raw bits (1.6 Mbit, about 0.5 s) and sends them over USB.
- LU4H: start at 1.536 MHz, wait 100 ms, then switch to 3.072 MHz.
- Mic and source fixed in a jig, 30 cm apart, on a soft surface. Swap only the mic, and keep the drive level the same.

## Measurements (each sample)
1. Quiet noise floor: Hann-windowed FFT of the bits, integrated 20-45 kHz.
2. Tone level and SNR at 25, 32 and 40 kHz.
3. The same tones with the mic turned 45 degrees.
4. Repeat one sample after removing and refitting it. This is the jig's error; smaller differences mean nothing.
5. LM4H only: 10 power cycles at 3.072 MHz. It must start every time.

The board samples at 96 kS/s, so nothing above 48 kHz is measured.

## Decision (proposed thresholds, change as needed)
- **Keep LM4H** if at every frequency its SNR is within 6 dB of LU4H, and its three samples agree within 3 dB.
- **Otherwise LU4H**, after confirming sourcing (not found in the JLCPCB library), footprint and the clock start-up change.
- If neither gives 20 dB SNR at 40 kHz, check the source and jig before judging the parts.
