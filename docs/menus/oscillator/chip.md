CHIP's own settings, only on a CHIP oscillator. Its WAVE is the oscillator's wave index, DUTY its pulse width and SYNC its feedback.

- **Model:** the chip family: COMBO (a SID-style chip, with its combined waves and ring mod), STEP (an NES-style APU: stepped triangle, three pulse duties, two noises), WAVE (4-bit, 32-step wavetable chips), POLY (an Atari POKEY-style chip: a square gated by polynomial counters, whose timbre jumps with the pitch) or BUZZ (an AY-3-8910-style chip, with its envelope at audio rate). Not affiliated with any chip's maker.
- **Macro:** a frame-rate arpeggio (OCT, 5TH, POW, MAJ, MIN, SUS, MAJ7, MIN7, DIM) or drum macro (KICK, SNAR, ZAP), as a tracker plays them.
- **Speed:** the frame rate the macro and VOL STEPS move at, 0 to 50: 6 Hz (an arp you can count) to 400 Hz (a buzzing chord). 25 is 50 Hz, a PAL tracker's rate. The OLED shows it in Hz.
- **Vol steps:** the voice's level, envelope and all, moves once a frame in 1.5 dB steps, as a tracker sets it.
