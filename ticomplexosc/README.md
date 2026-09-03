# Super Simple Osc

Three-in-one oscillator/voice firmware for the **tissd** PCB (Daisy Patch SM) —
the sound-making counterpart to the Super Simple Delay on the same board.
Same panel as `TissdDelay`, completely different job: this one makes the sound
instead of processing it.

| mode | STATE led (right) | engine | status |
|------|-------------------|--------|--------|
| 1 | **off** | **DRONE** — additive stack + Buchla wavefolder + noise FM | implemented |
| 2 | **on** | **ACID** — Open303 TB-303 model | implemented |
| 3 | **blinking** | **PERC** — FM percussion, kick → hat off one voice | implemented |

**RIGHT button (B) cycles the mode.** All three engines are real now.

---

## Panel

**LEFT button (A) is SHIFT.** Hold it and the six knobs address a second layer.
**Tap it** (under 250 ms) and the module plays a manual note — useful for
bring-up, and for hearing it with nothing patched.

Knobs use **catch-on-move takeover**: switching mode or layer never jumps a
parameter. A knob is ignored until you move it ~2% of its travel, then it takes
over. (A knob already sitting on the stored value takes over immediately.)

### Shared jacks — all modes

| jack | function |
|------|----------|
| `clk_in` (top L) | **GATE / TRIGGER** — note on/off |
| `freeze_gate` (top M) | **ACCENT** — high at gate-on = accented note |
| `time cv` (mid, jack 1) | **V/OCT** — 1V/oct, 0V = C2. The TIME knob has no CV in exchange |
| every other CV jack | sums into its own knob, base layer only |
| `clk_out` | gate thru |
| `inL` / `inR` | unused (free for a future external-input mode) |

### Mode 1 — DRONE (STATE led off)

Additive, not subtractive: there is no filter anywhere in the path. It starts at
a pure sine and *adds* harmonics — a 16-partial stack shaped by three controls,
then a Buchla-style triangle wavefolder with a symmetry offset for the harmonics
an additive stack can't reach. Three copies of the stack drift against each
other for the beating.

**It always sounds.** V/OCT alone is enough; the gate jack is ignored in this
mode, and nothing but a mode switch can silence it.

| knob | base layer | hold A (shift) |
|------|-----------|----------------|
| MIX (top) | **OCTAVE** −3…+2, detented | **FINE TUNE** ±1 semitone |
| TIME (mid L) | **PARTIALS** 1…16 | **EVEN/ODD** all ↔ odd only |
| FBK (mid R) | **NOISE** — FM depth, to ±9 semitones | **NOISE COLOUR** brown → pink → white |
| VERB (bot L) | **FOLD** — wavefolder timbre | **SYMMETRY** — fold offset |
| SIZE (bot M) | **DRIFT** — detune + motion | **DRIFT RATE** 0.02…0.5 Hz |
| LPF (bot R) | **TILT** — dark ↔ bright | **WIDTH** mono ↔ wide |

**Noise is a modulator here, not a layer.** It pushes the frequency of the whole
stack around rather than sitting on top as hiss, so the tone itself goes grainy
and unstable. That makes NOISE COLOUR a character control instead of a tone
control: brown is a slow drunken wobble, pink burbles, white is fizz and grain.
Only a small, curved amount of noise is heard directly, for air. The knob is
tapered (`kFmCurve`) so the bottom of its travel stays gentle.

Basic shapes, since the stack can make all of them: **sine** = PARTIALS at
minimum. **Saw** = TILT to slope 1 (around 11 o'clock), PARTIALS up, EVEN/ODD
full. **Square** = same but EVEN/ODD to odd only. **Triangle** = odd only with
TILT darker. FOLD then takes any of them somewhere else.

### Mode 2 — ACID (STATE led on)

| knob | base layer | hold A (shift) |
|------|-----------|----------------|
| MIX (top) | **OCTAVE** −2…+2, detented | **DRIVE** — post-filter overdrive |
| TIME (mid L) | **DECAY** — filter env, 30…3000 ms | **SLIDE TIME** 0…250 ms (303 = 60) |
| FBK (mid R) | **ENV MOD** 0…100 % | **AMP DECAY** 16…3000 ms (303 = 1230) |
| VERB (bot L) | **ACCENT** amount 0…100 % | **WAVEFORM** saw ↔ square |
| SIZE (bot M) | **RESONANCE** 0…100 % | **VOLUME** −24…+12 dB |
| LPF (bot R) | **CUTOFF (VCF)** 200 Hz…6 kHz | **FINE TUNE** ±1 semitone |

**Slides.** One gate jack can't express overlapping notes, so pitch is read from
V/OCT every block and pushed through the 303's own slew limiter. Turn SLIDE up
and every pitch change glides; at 0 it snaps. Accent decay is fixed at the stock
303's 200 ms.

**Distortion** is a separate stage after the filter, not `TeeBeeFilter::setDrive`
— in `TB_303` filter mode Open303 ignores its own drive parameter.

### Mode 3 — PERC (STATE led blinking)

One voice for the whole kit: kicks and toms from the FM pair under a steep
pitch sweep, snares by mixing coloured noise into the body, rims and clanks from
inharmonic ratios at high index, hats from white noise through the highpass end
of TONE with the phaser supplying the metallic comb.

| knob | base layer | hold A (shift) |
|------|-----------|----------------|
| MIX (top) | **DECAY** 10 ms…2 s | **PITCH DECAY** 3…300 ms |
| TIME (mid L) | **FM RATIO** 0.5×…12× | **PITCH AMOUNT** 0…4 octaves |
| FBK (mid R) | **FM INDEX** 0…12 | **DRIVE** |
| VERB (bot L) | **NOISE** level | **NOISE COLOUR** brown → pink → white |
| SIZE (bot M) | **LEVEL** — velocity | **PHASER** depth |
| LPF (bot R) | **TONE** lp → bp → hp | **PHASER RATE** 0.05…8 Hz |

Needs a trigger on `clk_in`. **Velocity is sampled at the hit**, so CV moving on
the `rsize` jack between triggers can't warble a tail that's already ringing.

**TONE is one knob doing two jobs**: it sweeps the cutoff 120 Hz…14 kHz *and*
morphs the response lowpass → bandpass → highpass, so the whole travel is a
single dark-to-thin sweep. (A plain low/high crossfade would notch out the
middle of the knob.)

The body decays faster than the noise (`kBodyDecayRatio`, 0.7) so a snare gets a
short thump under a longer rattle from one DECAY knob.

Starting points: **kick** — low V/OCT, index near 0, decay ~250 ms, noise off,
tone dark. **Snare** — noise ~50 %, colour pink, decay ~200 ms, tone mid.
**Hat** — ratio high, index high, noise full, colour white, decay ~40 ms, tone
near max, phaser up.

---

## The engine

`open303/` is Robin Schmidt's **Open303** (MIT — see `open303/LICENSE`), taken
from [midilab/jc303](https://github.com/midilab/jc303)'s copy of the
[upstream sources](https://github.com/RobinSchmidt/Open303). That's the real
model: mip-mapped 303 saw/square wavetables, the TeeBee ladder with the highpass
inside its feedback loop, the measured env-mod mapping, 4× oversampling with a
12th-order elliptic decimator.

It is vendored **unmodified except for two clearly-marked embedded patches**:

1. **`rosic_FourierTransformerRadix2.cpp` — no heap.** libDaisy's linker script
   leaves `.heap` empty, so `new`/`delete` would fail at runtime. The FFT is
   only used to render the wavetables at init, always at N = 2048, and there is
   one transformer per wavetable — so each one is handed a fixed workspace from
   a small static pool in SDRAM instead of allocating. Workspaces are *not*
   shared: `setDirection()` conjugates the twiddle table in place.
2. **`rosic_MipMappedWaveTable.cpp` — out-of-bounds write.** `initPrototypeTable()`
   looped to `tableLength+4` over a `tableLength` array, writing four doubles
   past the end. Harmless on a desktop, undefined behaviour here, and gcc warns.

The firmware also bypasses `Open303::noteOn()`, which pushes onto a `std::list`
(heap again). `mode_acid.cpp` subclasses `Open303` and drives the protected
trigger/slide/release path directly, with **float** note numbers so V/OCT is
continuous instead of quantised to semitones.

`Open303` is 422 kB — it lives in SDRAM, placement-new'd in `main()` after
`panel.Init()`, because an SDRAM object with a constructor hard-faults at boot
(the SDRAM controller isn't running until `hw.Init()`).

## Files

| file | what |
|------|------|
| `SuperSimpleOsc.cpp` | panel glue, mode manager, LEDs, V/OCT, arenas |
| `ti_voice.h` | the `Voice` interface + `Ctl` struct every mode receives |
| `ti_params.h` | catch-on-move knob bank (3 modes × 2 layers × 6 knobs) |
| `mode_drone.cpp` | **mode 1** — additive stack + wavefolder + coloured noise |
| `mode_acid.cpp` | **mode 2** — Open303 wrapper + control mapping |
| `mode_perc.cpp` | **mode 3** — FM pair + coloured noise + tone morph + phaser |
| `ti_noise.h` | brown/pink/white noise, shared by drone and perc |
| `open303/` | vendored Open303 DSP (MIT) |

Adding a mode = one `.cpp` implementing `ti::Voice` + a factory, an arena, and
one line in the `voices[]` table.

## Build / flash

```sh
make                # build
make program-dfu    # flash over USB (hold BOOT, tap RESET, release BOOT)
```

Boot check: both LEDs flash twice, then the STATE led shows the mode. If both
LEDs **alternate rapidly forever**, a voice didn't fit in its SDRAM arena —
raise `kAcidArena` / `kChordArena` / `kPercArena` in `SuperSimpleOsc.cpp`.

### ⚠ Flash space — read before adding modes 2 and 3

The build sits at **97.5% of the 128 kB internal flash** (~3 kB spare), and
about 88 kB of that is the fixed libDaisy/HAL/libm baseline that every Patch SM
firmware pays. `-Os` only buys back ~2 kB. It still flashes normally today, but
**the next real addition will overflow it.** The Makefile carries the switch
ready to uncomment.

The fix is the Daisy bootloader, which moves the app out of internal flash:

```sh
make program-boot           # once per module: flashes the Daisy bootloader
# then add to the Makefile, above the core include:
#   APP_TYPE = BOOT_SRAM    # ~480 kB of program space
make program-dfu            # flashes the app itself
```

Costs a ~2 s boot delay and the one-time bootloader flash. Nothing else in the
firmware changes. Worth doing before mode 2 lands.

## Tuning / calibration

- **V/OCT**: `kVoctSpan` (semitones across ±5 V) and `kVoctBase` (note at 0 V) at
  the top of `SuperSimpleOsc.cpp`. Tracking sharp/flat across octaves → trim
  `kVoctSpan`; a constant offset → `kVoctBase`, or just use FINE TUNE.
- **Mode ranges**: each engine keeps its constants in one block at the top of
  its own file. `mode_drone.cpp` — octave range, detune/drift depth, fold gain,
  spectral slope. `mode_acid.cpp` — cutoff, decay, drive, volume.
  `mode_perc.cpp` — decay range, FM ratio/index, tone sweep, pitch sweep,
  phaser notch centres and depth.
- **Knob takeover sensitivity**: `ParamBank::kCatch` in `ti_params.h`.

## Known / to watch on hardware

- **CPU load is unmeasured.** Open303 runs 4× oversampled in double precision;
  estimated 20–30% at 48 kHz/480 MHz, but that's arithmetic, not a measurement.
  The drone mode is far cheaper — one `sinf` per voice per sample.
- The drone's wavefolder is a hard triangle fold, so heavy FOLD on a bright,
  many-partial stack can alias. It's tame at the low fundamentals this mode is
  built for; if it bites, `kFoldMax` is the knob.
- Drone gain staging is set so the worst case — three voices in phase, bright
  stack, brightness makeup applied — stays under 1.0 into the folder, which is
  what keeps FOLD at zero genuinely clean. If you raise `kBrightLift` or
  `kAmpSum`, drop `kVoiceGain` to match or FOLD stops having a clean end.
- Sweeping **AMP DECAY** while a note is ringing moves the envelope's phase
  boundaries and may click. It's a shift-layer control, so this is rare.
- Boot is slower than usual: the two wavetable mip-maps are FFT-rendered at
  init, before audio starts.
