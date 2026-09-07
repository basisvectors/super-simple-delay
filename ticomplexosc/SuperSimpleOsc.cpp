/** SuperSimpleOsc.cpp — Tarab Instruments Super Simple Osc
 *
 *  Three-engine oscillator firmware for the tissd panel (Daisy Patch SM) —
 *  the sound-making counterpart to the Super Simple Delay on the same PCB.
 *
 *  Three sound engines on one 6-knob panel, selected with the RIGHT button.
 *  The RIGHT LED (pcb: STATE) is the mode indicator:
 *
 *      LED off       MODE 1  DRONE  — additive + wavefolder     (mode_drone.cpp)
 *      LED on        MODE 2  ACID   — Open303 TB-303 model      (mode_acid.cpp)
 *      LED blinking  MODE 3  PERC   — FM percussion voice       (mode_perc.cpp)
 *
 *  The LEFT button (A) is SHIFT: hold it and the six knobs address a second
 *  layer of parameters. The LEFT LED (pcb: CLOCK) blinks fast while shift is
 *  held; otherwise it follows the gate input. TAPPING A (a short press, under
 *  250 ms) fires a manual note — handy for bring-up and for hearing the thing
 *  with nothing patched into the gate jack.
 *
 *  Knobs use catch-on-move takeover (see ti_params.h), so switching mode or
 *  layer never jumps a parameter — a knob only takes over once you move it.
 *
 *  SHARED JACK MAP (each mode documents its own knob functions)
 *  -----------------------------------------------------------
 *    clk_in       gate / trigger
 *    freeze_gate  accent
 *    time cv      V/OCT, 1V/oct, 0V = C2   (so TIME's knob has no CV)
 *    every other cv jack sums into its own knob, base layer only
 *    clk_out      gate thru
 *
 *  Build: make            Flash: make program-dfu
 */

#include "daisysp.h"
#include "../tissd.h"
#include "ti_voice.h"
#include "ti_params.h"

using namespace daisy;
using namespace tissd;

// ---------------------------------------------------------------------------
// V/OCT calibration. The Patch SM's bipolar CV inputs read -5V..+5V as
// -1..+1, so one volt is 0.2 and an octave is 12 * 0.2 = 2.4 semitone-units
// per 0.2 of reading -> 60 semitones across the full +-5V swing.
//
// If the module tracks sharp or flat over several octaves, trim kVoctSpan;
// if every note is offset by the same amount, trim kVoctBase (or just use the
// FINE TUNE knob on the shift layer).
// ---------------------------------------------------------------------------
static const float kVoctSpan = 60.f; /* semitones across -5V..+5V */
static const float kVoctBase = 36.f; /* MIDI note at 0V (C2) */

// ---------------------------------------------------------------------------
// SDRAM arenas for the voices.
//
// Objects with constructors CANNOT be plain SDRAM globals — the SDRAM
// controller isn't running until hw.Init(), so the constructor would write to
// dead memory and hard-fault at boot (no LEDs, no audio, looks bricked). We
// reserve raw bytes here (an array of char has no constructor, so boot touches
// nothing) and placement-new the voices in main() after panel.Init().
//
// The acid voice is the big one: Open303 carries two mip-mapped wavetables of
// 12 x 2052 doubles each, ~430 kB in total.
// ---------------------------------------------------------------------------
static const size_t kDroneArena = 64 * 1024;
static const size_t kAcidArena  = 640 * 1024;
static const size_t kPercArena  = 128 * 1024; /* the phaser stages are ~77 kB */

alignas(8) static unsigned char DSY_SDRAM_BSS drone_mem[kDroneArena];
alignas(8) static unsigned char DSY_SDRAM_BSS acid_mem[kAcidArena];
alignas(8) static unsigned char DSY_SDRAM_BSS perc_mem[kPercArena];

// ---------------------------------------------------------------------------
enum ModeId
{
    MODE_DRONE = 0,
    MODE_ACID,
    MODE_PERC,
    NUM_MODES
};

Tissd          panel;
ti::Voice*     voices[NUM_MODES] = {nullptr, nullptr, nullptr};
ti::ParamBank  bank;

static float g_sr = 48000.f;

// mode switching (click-free: fade out, swap, fade in)
static int   cur_mode  = MODE_DRONE;
static int   req_mode  = MODE_DRONE;
static float fade      = 0.f; /* starts at 0 so boot fades in */
static float fade_step = 1.f / 240.f;

// gate edge detection + LED timers
static bool     prev_gate       = false;
static uint32_t gate_flash_till = 0;
static uint32_t trig_flash_till = 0;
static uint32_t last_trig_ms    = 0;

// both buttons distinguish a tap from a hold
static const uint32_t kTapMs        = 250; /* shorter than this = a tap */
static const uint32_t kManualNoteMs = 150; /* length of the manual note */
static uint32_t       a_press_ms    = 0;
static uint32_t       manual_till   = 0;
static uint32_t       b_press_ms    = 0;
static bool           b_held        = false; /* right button held past kTapMs */

// ---------------------------------------------------------------------------
void AudioCallback(AudioHandle::InputBuffer,
                   AudioHandle::OutputBuffer out,
                   size_t                    size)
{
    panel.ProcessControls();
    uint32_t now = System::GetNow();

    // --- buttons -----------------------------------------------------------
    /* TimeHeldMs() reads 0 once the button is released, so time taps here.
     * The mode now changes on RELEASE, not press — a press can't yet be told
     * apart from the start of a hold. */
    if(panel.button_b.RisingEdge())
    {
        b_press_ms = now;
        b_held     = false;
    }
    if(panel.button_b.Pressed() && (now - b_press_ms) >= kTapMs)
        b_held = true;
    if(panel.button_b.FallingEdge())
    {
        if(!b_held)
            req_mode = (req_mode + 1) % NUM_MODES; /* commit after fade-out */
        b_held = false;
    }

    if(panel.button_a.RisingEdge())
        a_press_ms = now;
    if(panel.button_a.FallingEdge() && (now - a_press_ms) < kTapMs)
        manual_till = now + kManualNoteMs;

    /* the deeper layer wins if somehow both are held */
    bool shift  = panel.button_a.Pressed();
    int  layer  = b_held ? ti::LAYER_SHIFT2
                         : (shift ? ti::LAYER_SHIFT : ti::LAYER_BASE);

    // --- commit a pending mode change once we've faded to silence ----------
    if(req_mode != cur_mode && fade <= 0.f)
    {
        voices[cur_mode]->Release();
        cur_mode = req_mode;
    }
    float fade_dir = (req_mode != cur_mode) ? -1.f : 1.f;

    ti::Voice* voice = voices[cur_mode];

    // --- knobs through the takeover bank -----------------------------------
    float knob[ti::kNumKnobs];
    for(int p = 0; p < ti::kNumKnobs; p++)
        knob[p] = panel.Knob((Param)p);
    bank.Process(knob, cur_mode, layer);

    // --- gates -------------------------------------------------------------
    bool gate_jack = panel.ClkIn();
    bool gate      = gate_jack || (now < manual_till);
    bool gate_on  = gate && !prev_gate;
    bool gate_off = !gate && prev_gate;
    prev_gate     = gate;

    if(gate_on)
    {
        gate_flash_till = now + 40;
        trig_flash_till = now + 60;
        last_trig_ms    = now;
    }

    // --- assemble the control struct ---------------------------------------
    ti::Ctl c;
    c.sr      = g_sr;
    int voct  = voice->VoctChannel();
    for(int p = 0; p < ti::kNumKnobs; p++)
    {
        float v = bank.Get(cur_mode, ti::LAYER_BASE, p);
        if(p != voct) /* the V/OCT jack is not an attenuator for its knob */
            v += panel.Cv((Param)p);
        c.p[p]    = ti::Clamp01f(v);
        c.alt[p]  = bank.Get(cur_mode, ti::LAYER_SHIFT, p);
        c.alt2[p] = bank.Get(cur_mode, ti::LAYER_SHIFT2, p);
    }
    c.note     = voct >= 0 ? kVoctBase + panel.Cv((Param)voct) * kVoctSpan
                           : kVoctBase;
    c.gate      = gate;
    c.gate_jack = gate_jack;
    c.gate_on   = gate_on;
    c.gate_off = gate_off;
    c.accent   = panel.FreezeGate();
    c.shift    = shift;

    voice->SetControls(c);

    // --- audio -------------------------------------------------------------
    for(size_t i = 0; i < size; i++)
    {
        fade += fade_dir * fade_step;
        if(fade < 0.f)
            fade = 0.f;
        else if(fade > 1.f)
            fade = 1.f;

        float l, r;
        voice->Process(l, r);
        out[0][i] = l * fade;
        out[1][i] = r * fade;
    }

    // --- LEDs --------------------------------------------------------------
    // right LED (STATE) = mode: off / on / blinking
    bool state_led;
    if(cur_mode == MODE_DRONE)
        state_led = false;
    else if(cur_mode == MODE_ACID)
        state_led = true;
    else
    {
        /* MODE_PERC: blink with the clock, or free-run when nothing is
         * patched so the mode is still identifiable */
        bool clocked = (now - last_trig_ms) < 2000;
        state_led    = clocked ? (now < trig_flash_till) : ((now >> 7) & 1);
    }
    panel.SetLedFreeze(state_led);

    // left LED (CLOCK) = which layer is showing, otherwise gate activity
    bool time_led;
    if(b_held)
        time_led = (now >> 5) & 1; /* layer 2 — twice as fast */
    else if(shift)
        time_led = (now >> 6) & 1; /* layer 1 */
    else
        time_led = gate || now < gate_flash_till;
    panel.SetLedTime(time_led);

    panel.SetClkOut(gate);
}

// ---------------------------------------------------------------------------
/** Something didn't fit in its arena — stay here and blink both LEDs in an
 *  unmistakable pattern rather than hard-faulting silently. */
static void ArenaError()
{
    while(1)
    {
        panel.SetLedTime(true);
        panel.SetLedFreeze(false);
        System::Delay(80);
        panel.SetLedTime(false);
        panel.SetLedFreeze(true);
        System::Delay(80);
    }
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

    panel.hw.SetAudioBlockSize(16);
    g_sr      = panel.hw.AudioSampleRate();
    fade_step = 1.f / (0.005f * g_sr); /* 5 ms mode-switch crossfade */

    /* SDRAM is up now — build the voices into the reserved bytes. Rendering
     * the Open303 wavetables (two mip-maps, FFT per octave) happens inside
     * this constructor and takes a moment; audio hasn't started yet. */
    voices[MODE_DRONE] = ti::CreateDroneVoice(drone_mem, kDroneArena);
    voices[MODE_ACID]  = ti::CreateAcidVoice(acid_mem, kAcidArena);
    voices[MODE_PERC]  = ti::CreatePercVoice(perc_mem, kPercArena);

    for(int m = 0; m < NUM_MODES; m++)
        if(voices[m] == nullptr)
            ArenaError();

    for(int m = 0; m < NUM_MODES; m++)
        voices[m]->Init(g_sr);

    bank.Init();
    for(int m = 0; m < NUM_MODES; m++)
        for(int l = 0; l < ti::NUM_LAYERS; l++)
        {
            float d[ti::kNumKnobs];
            voices[m]->Defaults(l, d);
            bank.SetDefaults(m, l, d);
        }

    panel.StartAudio(AudioCallback);
    while(1)
    {
        // everything happens in the audio callback
    }
}
