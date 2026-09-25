# TissdDelay — modeled tape delay + space reverb for tissd

Port of `tape-delay-daisysm/TapeDelay` to the 6-knob tissd panel, with the
tape model rebuilt closer to the original gen~ "Magnetic" code
(`tape-delay-daisysm/TapeDelay/gentildacode.cpp`) and the old firmware's
bugs fixed.

## Signal flow

```
audio in ──> tape delay ──[MIX: 0 = fully dry · 1 = fully echoed]──>
           ──> space reverb ──[VERB: 0 = fully dry · 1 = fully wet]──> out
```

MIX at 0 **and** VERB at 0 = pure dry passthrough. Both engines keep
running in the background, so tails are always there when you open a knob.

## Panel

| control | function |
|---|---|
| MIX knob (+CV) | delay dry/wet |
| TIME knob (+CV) | delay time 10 ms–5 s (pow 2.5 curve); clock divider when clocked; stutter slice length while stuttering |
| FBK knob (+CV) | feedback, up to 120 % (self-oscillation, saturator-bounded) |
| VERB knob (+CV) | reverb dry/wet |
| SIZE knob (+CV) | reverb size — at max the tank stretches ×1.6 with near-infinite decay |
| LPF knob (+CV) | tape loop tone, 400 Hz–18 kHz log (longer delays auto-darken) |
| clk_in | 4 PPQN clock in — TIME becomes a musical divider (1/32 … 4 bars) |
| freeze_gate | **stutter** while high — loops the last [delay time] of tape |
| clk_out | pulse at delay period, 10 % duty |
| button a (hold) | **feedback swell** — dub-style momentary: loop to ~100 %, input keeps writing |
| button b (tap) | reverb mode: plate ⇄ shimmer |
| button b (hold 500 ms) | reverse toggle |
| LED time | blinks at delay period (inverted duty = 90 % while reverse is on) |
| LED freeze | fast blink while stuttering; otherwise on = shimmer engaged |

## Performance gestures

**Swell (button a, hold).** A dub freeze that *isn't* freeze: the loop gain
jumps to ~100 % with the AGC drive faded out (same trick as freeze — stable
by construction), but the input **keeps writing**. Phrases layer on top of
each other into a growing, saturating loop; the tape saturator is the only
ceiling, so it can't run away. Attack ~12 ms (grabs the loop), release
~140 ms (hands it back to the FBK knob gently). Layer phrase after phrase,
then let go and hear the knob's feedback eat the stack.

**Stutter (freeze-gate jack, while high).** The tape halts and the last
*[current delay time]* of material loops — the play head gets "caught" in
its own history. Slice length = delay time, so:

- **Internal clock:** TIME sets slice length *and* repeat rate — 10 ms is a
  pitched buzz, 80–200 ms is classic stutter, 1 s+ is a loop. Turn TIME
  while holding the gate and the slice resizes live.
- **External clock:** the divided time is a musical phrase length (an 8th,
  a bar, …) — hold the gate and the phrase repeats like a looper,
  Hologram Microcosm-style.

De-clicked three ways: the loop plays through two sin²-windowed heads half
a slice apart (the splice always lands at zero gain under the other head's
middle — no per-loop click, no level dip), engage crossfades in over ~4 ms,
and release fades out over ~15 ms while the heads drift out at 1× speed.
Hysteresis ducking stays live, so stutters duck under fresh playing.
Release the gate and the delay resumes right where it paused, with the
stutter's tail feeding back into the echoes.

**Shimmer (button b, tap).** Morphs the reverb from plate to shimmer over
~50 ms: the tank ends feed an octave-up grain shifter (decorrelated L/R)
whose output is re-injected into the tank, so the tail re-pitches upward
on every round trip — the bloom *is* the shimmer. A 6 kHz LP on the
shifted path keeps it silky. Tap again to return to plate.

## Tape model (from the gen~ code)

- **Record path:** input + feedback → `tnhLam` tanh-Lambert tape saturation,
  driven by an input envelope follower (AGC + post-compensation) so loud
  transients squash like real tape.
- **Play path:** hermite-interpolated read with **wow & flutter** (slow sine +
  smoothed noise; killed during freeze, like gen) → '201' trap-filter
  topology: one-pole LP → intentionally "wrong" one-pole HP (147 Hz) →
  hysteresis ducking (echoes hide under loud program) → soft limit → DC block.
- **Feedback** is taken post-filter, up to 1.33 gain — bounded by the
  saturator, so self-oscillation is musical, not fatal.

## Reverb (swappable post-FX slot)

Dattorro-plate-derived figure-8 tank at 48 kHz: predelay → 4 input-diffusion
allpasses → cross-coupled L/R tank halves, each with an **LFO-modulated
allpass** (the tail never rings metallic), damping LP, and a 40 Hz loop HP
for stability at huge decay. Stereo out from a 7-tap decorrelated matrix.
`SIZE` scales all tank lengths ×0.7–×1.6 (glides on change), decay
0.45 → 0.995, predelay 8–68 ms. Output is soft-bounded at ±1 — no fixed
makeup gain to clip the codec.

### Swapping in a different effect

The reverb is just the current occupant of the **post-effect slot** at the
end of the chain (`post_effect.h`). Any class implementing the
`tissd::PostEffect` interface can take its place:

```cpp
class PostEffect {
    virtual void Init(float sample_rate) = 0;             // once at startup
    virtual void SetParam(float p) = 0;                   // SIZE knob, 0..1, per block
    virtual void SetAlt(bool alt) {}                      // button B tap (optional)
    virtual void Process(float inL, float inR,
                         float& outL, float& outR) = 0;   // per sample, 100% WET out
};
```

Every slot effect gets three panel controls: **VERB** (dry/wet — handled by
the firmware outside your class, so knob-at-0 is always bit-exact dry),
**SIZE** (your macro param via `SetParam`), and **button B tap** (your mode
toggle via `SetAlt` — the stock reverb uses it for plate⇄shimmer). To swap:
write your class (template in `post_effect.h`), then in `TissdDelay.cpp`
change the `#include` and the `using FxType = ...` line in the marked
POST-EFFECT SLOT section. If it needs big buffers, keep them as members —
the slot storage is raw bytes in the 64 MB SDRAM, placement-new'd in
`main()` after the SDRAM controller starts (a plain SDRAM global with
constructors/virtuals would hard-fault at boot).

## Fixes vs the old TapeDelay firmware

1. **Freeze blow-up:** the old code needed a magic `0.85` feedback trim and
   still forced full-wet. Freeze now crossfades the loop to unity (0.9995)
   and bypasses the AGC drive — stable by construction, MIX stays live.
2. **Reverse dead time:** the old code fed back silence for up to 2.5 s
   while a dedicated 2.8 MB reverse buffer filled. Reverse is now two
   sin²-crossfaded heads reading the main tape backward — instant, and uses
   zero extra memory.
3. **Wow/flutter** was advertised in the old README but never implemented.
   It is real now.

## Build

```
make            # compile (libs: ../../libDaisy, ../../DaisySP)
make program-dfu   # flash over USB (hold BOOT, tap RESET, release BOOT)
```

Hardware abstraction is in `../tissd.h` — knob/jack/LED/button pin mapping
lives there, one edit fixes every firmware.
