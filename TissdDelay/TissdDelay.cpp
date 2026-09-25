/** TissdDelay.cpp — modeled tape delay + space reverb for the tissd module
 *
 *  Port of tape-delay-daisysm/TapeDelay to the 6-knob tissd panel, with the
 *  tape model deepened toward the original gen~ 'Magnetic' code and the old
 *  firmware's bugs fixed (see tape_engine.h header for the full list).
 *
 *  SIGNAL FLOW (as requested):
 *      audio in -> [delay  | MIX knob: 0 = fully dry, 1 = fully echoed]
 *               -> [reverb | VERB knob: 0 = fully dry, 1 = fully wet]
 *      both at 0 -> pure dry passthrough.
 *
 *  PANEL
 *  -----
 *  Knobs:  MIX  = delay dry/wet        TIME = delay time / clock divider
 *          FBK  = feedback (to 120%)   VERB = reverb dry/wet
 *          SIZE = reverb size (full = huge)   LPF = tape loop tone
 *  CV ins: one per knob, summed with the knob (bipolar, clamped 0..1)
 *  Gates:  clk_in = 4 PPQN clock sync   freeze_gate = STUTTER (while high)
 *          clk_out = pulse at delay period (10% duty)
 *  LEDs:   time   = blinks at delay period (inverted duty in reverse)
 *          freeze = fast blink while stuttering, otherwise shows shimmer
 *  Buttons: a (hold) = feedback SWELL — dub-style: loop jumps to ~100%
 *             with a unity record path while the input keeps writing, so
 *             phrases layer into a growing, saturating loop; release
 *             glides back to the FBK knob
 *           b (tap)  = reverb mode: plate <-> shimmer
 *           b (hold) = reverse toggle (kept from the previous panel map)
 *
 *  STUTTER (freeze-gate jack): while the gate is high the tape halts and
 *  the last [delay time] of material loops. TIME knob = slice length AND
 *  repeat rate (they're the same thing). Internal clock: slice = the time
 *  value in ms (10 ms buzz .. 5 s loop). External clock: the divided time
 *  is a musical phrase length — hold the gate and it repeats like a
 *  looper, Microcosm-style. De-clicked: the loop plays through dual
 *  sin^2-windowed heads (splice hidden at zero gain), engage/release are
 *  short crossfades; ducking stays live, so stutters sit under fresh
 *  playing.
 *
 *  TAPE MODEL (port of gen~ 'Magnetic', simplified to one character)
 *    record:  input + feedback -> envelope-driven tnhLam tape saturation
 *    play:    hermite read + wow/flutter -> '201' LP/'wrong'-HP trap filters
 *             -> hysteresis ducking -> soft limit -> DC block -> feedback
 *    freeze:  input muted, loop locked at 0.9995 — stable by construction
 *    reverse: two sin^2-windowed heads read the tape backward — instant on
 */

#include "daisysp.h"
#include "../tissd.h"
#include "tape_engine.h"
#include <new> /* placement new */

// ---------------------------------------------------------------------------
// POST-EFFECT SLOT — the swappable end-of-chain processor.
// Any class implementing tissd::PostEffect works here (see post_effect.h
// for the contract + a minimal template).
//
// IMPORTANT: objects living in SDRAM cannot be normal globals — their
// constructors would write to SDRAM before main() starts the SDRAM
// controller (hard fault at boot: no LEDs, no audio). So we reserve raw
// bytes here (no constructor = nothing touches memory at boot) and
// placement-new the objects in main() AFTER panel.Init().
//
// To swap effects: change the #include + FxType below (2 lines).
// ---------------------------------------------------------------------------
#include "space_reverb.h"
using FxType = tissd::SpaceReverb; /* <- your effect class */
alignas(8) unsigned char DSY_SDRAM_BSS fx_raw[sizeof(FxType)];
tissd::PostEffect* fx = nullptr;   /* constructed in main() */

using namespace daisy;
using namespace daisysp;
using namespace tissd;

Tissd panel;

/* tape engine: same raw-bytes + placement-new treatment as the fx slot */
alignas(8) unsigned char DSY_SDRAM_BSS tape_raw[sizeof(TapeEngine)];
TapeEngine* tape = nullptr;

float g_sr = 48000.f;

// --- state -----------------------------------------------------------------
bool     reverse      = false;
bool     shimmer      = false;
bool     b_down       = false; /* button B currently held */
bool     b_long       = false; /* button B hold already fired (reverse) */
bool     stutter_armed = false; /* gate seen low at least once since boot */
bool     is_clocked   = false;
uint32_t last_clock_tick = 0;
float    clock_quarter_ms = 500.f;
float    led_phase = 0.f;

// --- helpers (ported from old TapeDelay.cpp) --------------------------------
float MapLog(float input, float min_freq, float max_freq)
{
    input = fclamp(input, 0.f, 1.f);
    return min_freq * powf(max_freq / min_freq, input);
}

/** Maps TIME knob to a musical divisor of the clocked quarter note */
float GetClockDivisor(float knob_position)
{
    static const float divisors[] = {
        1.0f / 8.0f,  // 0: 1/32
        1.0f / 6.0f,  // 1: 1/16 triplet
        1.0f / 4.0f,  // 2: 1/16
        3.0f / 8.0f,  // 3: 1/16 dotted
        1.0f / 3.0f,  // 4: 1/8 triplet
        1.0f / 2.0f,  // 5: 1/8
        3.0f / 4.0f,  // 6: 1/8 dotted
        2.0f / 3.0f,  // 7: 1/4 triplet
        1.0f,         // 8: 1/4
        3.0f / 2.0f,  // 9: 1/4 dotted
        4.0f / 3.0f,  // 10: 1/2 triplet
        2.0f,         // 11: 1/2
        3.0f,         // 12: 1/2 dotted
        4.0f,         // 13: 1 bar
        6.0f,         // 14: 1 bar dotted
        8.0f,         // 15: 2 bars
        12.0f,        // 16: 3 bars
        16.0f         // 17: 4 bars
    };
    static const int num_divisors = sizeof(divisors) / sizeof(divisors[0]);

    knob_position = fclamp(knob_position, 0.f, 1.f);
    float index   = knob_position * (num_divisors - 1);
    int   idx     = (int)index;
    float frac    = index - idx;
    if(idx >= num_divisors - 1)
        return divisors[num_divisors - 1];
    return divisors[idx] * powf(divisors[idx + 1] / divisors[idx], frac);
}

// --- audio ------------------------------------------------------------------
void AudioCallback(AudioHandle::InputBuffer  in,
                   AudioHandle::OutputBuffer out,
                   size_t                    size)
{
    panel.ProcessControls();
    uint32_t now = System::GetNow();

    // buttons & gates:
    //   A held       = feedback swell (momentary dub freeze)
    //   B tap        = reverb mode: plate <-> shimmer
    //   B held 500ms = reverse toggle (kept from the previous panel map)
    //   freeze gate  = stutter, while high
    if(panel.button_b.RisingEdge())
    {
        b_down = true;
        b_long = false;
    }
    if(b_down && !b_long && panel.button_b.TimeHeldMs() >= 500.f)
    {
        reverse = !reverse;
        b_long  = true;
    }
    if(panel.button_b.FallingEdge())
    {
        if(!b_long)
            shimmer = !shimmer;
        b_down = false;
    }
    /* stutter gate arming: the gate must be seen LOW at least once since
     * boot before stutter can engage. A floating, stuck-high, or inverted
     * freeze jack can then never halt the tape silently — while the gate
     * is (wrongly) high the module stays a normal delay+reverb instead of
     * going mute. A real gate idles low, so this arms within one block. */
    bool gate_raw = panel.FreezeGate();
    if(!gate_raw)
        stutter_armed = true;
    bool stutter = stutter_armed && gate_raw;

    // clock sync (4 PPQN): quarter note = 4x the tick interval
    if(panel.ClkInTrig())
    {
        float interval = (float)(now - last_clock_tick);
        if(interval > 10.f && interval < 1500.f)
        {
            clock_quarter_ms = interval * 4.f;
            is_clocked       = true;
        }
        last_clock_tick = now;
    }
    if(now - last_clock_tick > 2000)
        is_clocked = false;

    // delay time: clock divider when clocked, 10ms..5s (pow 2.5) when free
    float time_v = panel.Value(TIME);
    float delay_ms;
    if(is_clocked)
        delay_ms = clock_quarter_ms * GetClockDivisor(time_v);
    else
        delay_ms = 10.f + powf(time_v, 2.5f) * 4990.f;
    delay_ms          = fclamp(delay_ms, 10.f, 4950.f);
    float delay_samps = delay_ms * 0.001f * g_sr;

    // LPF knob -> loop tone; gen 'freqatten': longer delays are darker
    float tNorm   = delay_samps / (float)kTapeMaxSamps;
    float freqatt = (1.f - tNorm * tNorm) * 0.534f + 0.501f;
    float cutoff  = MapLog(panel.Value(LPF), 400.f, 18000.f) * freqatt;

    tape->SetDelaySamps(delay_samps);
    tape->SetFeedback(panel.Value(FBK));
    tape->SetCutoff(cutoff);
    tape->SetSwell(panel.button_a.Pressed());
    tape->SetStutter(stutter);
    tape->SetReverse(reverse);
    fx->SetParam(panel.Value(SIZE));
    fx->SetAlt(shimmer);

    float mix  = panel.Value(MIX);
    float verb = panel.Value(VERB);

    static float mix_s = 0.f, verb_s = 0.f;
    for(size_t i = 0; i < size; i++)
    {
        fonepole(mix_s, mix, 0.002f);
        fonepole(verb_s, verb, 0.002f);

        float wetL, wetR;
        tape->Process(in[0][i], in[1][i], wetL, wetR);

        // delay dry/wet -> post effect (chain order per request)
        float preL = in[0][i] * (1.f - mix_s) + wetL * mix_s;
        float preR = in[1][i] * (1.f - mix_s) + wetR * mix_s;

        float fxL, fxR;
        fx->Process(preL, preR, fxL, fxR); // always 100% wet

        // VERB knob: universal dry/wet for whatever sits in the slot
        out[0][i] = preL * (1.f - verb_s) + fxL * verb_s;
        out[1][i] = preR * (1.f - verb_s) + fxR * verb_s;
    }

    // tempo phase: LED + clk_out mirror the delay period
    led_phase += (float)size / delay_samps;
    if(led_phase >= 1.f)
        led_phase -= 1.f;
    panel.SetLedTime(led_phase < (reverse ? 0.9f : 0.1f)); // inverted in reverse
    // state LED: fast blink while stuttering, otherwise shimmer indicator
    panel.SetLedFreeze(stutter ? ((now >> 6) & 1) : shimmer);
    panel.SetClkOut(led_phase < 0.1f);
}

int main(void)
{
    panel.Init();

    // power-on hello: both LEDs flash twice = "yes, it's alive"
    for(int i = 0; i < 2; i++)
    {
        panel.SetLedTime(true);
        panel.SetLedFreeze(true);
        System::Delay(120);
        panel.SetLedTime(false);
        panel.SetLedFreeze(false);
        System::Delay(120);
    }

    g_sr = panel.hw.AudioSampleRate();

    /* SDRAM is up now (panel.Init did it) — construct the engines into the
     * raw SDRAM bytes reserved above */
    tape = new (tape_raw) TapeEngine();
    fx   = new (fx_raw) FxType();
    tape->Init(g_sr);
    fx->Init(g_sr);
    panel.StartAudio(AudioCallback);
    while(1)
    {
        // everything happens in the audio callback
    }
}
