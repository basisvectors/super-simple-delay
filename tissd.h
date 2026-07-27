/** tissd.h — Tarab Instruments Super Simple Delay (6-knob) hardware abstraction
 *
 *  WHAT THIS IS
 *  ------------
 *  This one file describes the ENTIRE front panel of the tissd module:
 *  which knob, jack, LED, and button is wired to which Daisy Patch SM pin.
 *  Firmware uses panel names (TIME, FBK, MIX, ...) instead of pin names,
 *  so if the hardware ever changes you only edit THIS file, in ONE place.
 *
 *  HOW TO USE IN A NEW FIRMWARE
 *  ----------------------------
 *  1. Either copy this file next to your .cpp and   #include "tissd.h"
 *     or keep it in the tissd/ folder and           #include "../tissd.h"
 *  2. No Makefile changes needed — headers are found automatically.
 *
 *  PANEL MAP (from tissd/readme.md — single source of truth)
 *  ---------------------------------------------------------
 *  Knobs:   mix=ADC_9  time=CV_7  fbk=CV_8  verb=ADC_10  size=ADC_11  lpf=ADC_12
 *  CV ins:  mix=CV_3  time=CV_1  fbk=CV_2  verb=CV_5  size=CV_6  lpf=CV_4
 *  Gates:   clk_in=GATE_IN_1  freeze_gate=GATE_IN_2  clk_out=GATE_OUT_1
 *  LEDs:    time=B7  freeze=B8
 *  Buttons: a(freeze)=D10  b(spare/reverse)=D1
 *  Audio:   inL/inR, outL/outR (fixed codec pins, nothing to set up)
 *  Spare:   GATE_OUT_2 (pin B6) not connected.
 *  Spare:   CV_OUT_1, CV_OUT_2 (pins C0, C10)  not connected.
 *
 *  MINIMAL FIRMWARE EXAMPLE
 *  ------------------------
 *  #include "daisysp.h"
 *  #include "tissd.h"
 *  using namespace daisy;
 *  using namespace daisysp;
 *  using namespace tissd;
 *
 *  Tissd panel;   // the whole front panel
 *                   // (don't name the variable "tissd" — it would collide
 *                   //  with the namespace)
 *
 *  void AudioCallback(AudioHandle::InputBuffer  in,
 *                     AudioHandle::OutputBuffer out,
 *                     size_t                    size)
 *  {
 *      panel.ProcessControls();          // once per block, before reading anything
 *
 *      float time = panel.Value(TIME);   // knob + CV jack summed, 0..1
 *      float fb   = panel.Value(FBK);
 *      // panel.Knob(MIX) -> knob only (0..1)   panel.Cv(MIX) -> CV jack only (-1..1)
 *
 *      for(size_t i = 0; i < size; i++)
 *      {
 *          out[0][i] = in[0][i];
 *          out[1][i] = in[1][i];
 *      }
 *
 *      if(panel.ClkInTrig())             // external clock pulse received
 *          panel.SetLedTime(true);
 *      if(panel.button_a.RisingEdge())   // freeze button pressed
 *          panel.SetLedFreeze(true);
 *  }
 *
 *  int main(void)
 *  {
 *      panel.Init();                     // Daisy Patch SM + panel setup
 *      // optional: panel.hw.SetAudioBlockSize(48);  (default is 4)
 *      panel.StartAudio(AudioCallback);  // buttons auto-adjust to real callback rate
 *
 *      while(1)
 *      {
 *          // slow stuff: LED blinking, USB logging, etc.
 *          // raw hardware when you need it: panel.hw.AudioSampleRate(),
 *          //                                panel.hw.PrintLine("..."), ...
 *      }
 *  }
 */

#pragma once

#include "daisy_patch_sm.h"

namespace tissd
{
/* These using-directives are contained inside namespace tissd —
 * they keep the tables below readable without polluting your firmware. */
using namespace daisy;
using namespace daisy::patch_sm;

// ---------------------------------------------------------------------------
// ANALOG MAP — the six parameters. Every knob has a partner CV jack,
// so ONE enum names them both: Value(TIME) = time knob + time CV jack.
// ---------------------------------------------------------------------------
enum Param
{
    MIX = 0, /**< top knob — effect dry/wet */
    TIME,    /**< middle-left knob — delay time */
    FBK,     /**< middle-right knob — feedback */
    VERB,    /**< bottom-left knob — reverb mix */
    SIZE,    /**< bottom-middle knob — reverb size */
    LPF,     /**< bottom-right knob — low-pass filter */
    NUM_PARAMS
};

/** ADC channel each KNOB is wired to (knobs read 0..1) */
constexpr int kKnobAdc[NUM_PARAMS] = {
    ADC_9,  /**< MIX  — pin A2 */
    CV_7,   /**< TIME — pin C8 */
    CV_8,   /**< FBK  — pin C9 */
    ADC_10, /**< VERB — pin A3 */
    ADC_11, /**< SIZE — pin D9 */
    ADC_12, /**< LPF  — pin D8 */
};

/** ADC channel each CV JACK is wired to (bipolar jacks read -1..1) */
constexpr int kCvAdc[NUM_PARAMS] = {
    CV_3, /**< MIX  jack — pin C3 */
    CV_1, /**< TIME jack — pin C5 */
    CV_2, /**< FBK  jack — pin C4 */
    CV_5, /**< VERB jack — pin C6 */
    CV_6, /**< SIZE jack — pin C7 */
    CV_4, /**< LPF  jack — pin C2 */
};

/** Per-knob range fix. Leave at 1.0. If a knob ever fails to reach its
 *  full 0..1 travel (e.g. a pot wired through a bipolar CV input circuit
 *  tops out around 0.66), raise its scale here (e.g. 1.5) — one place,
 *  and every firmware using this header is fixed. */
constexpr float kKnobScale[NUM_PARAMS] = {1.f, 1.f, 1.f, 1.f, 1.f, 1.f};

// ---------------------------------------------------------------------------
// DIGITAL MAP
// ---------------------------------------------------------------------------
constexpr Pin kPinLedTime   = DaisyPatchSM::B7;  /**< top-left LED (pcb: CLOCK) */
constexpr Pin kPinLedFreeze = DaisyPatchSM::B8;  /**< top-right LED (pcb: STATE) */
constexpr Pin kPinButtonA   = DaisyPatchSM::D10; /**< left button (freeze) */
constexpr Pin kPinButtonB   = DaisyPatchSM::D1;  /**< right button (spare/reverse) */

/** Simple clamp, so this header doesn't need daisysp.h */
inline float Clamp01(float x)
{
    return x < 0.f ? 0.f : (x > 1.f ? 1.f : x);
}

// ---------------------------------------------------------------------------
// The panel object
// ---------------------------------------------------------------------------
struct Tissd
{
    /** The raw Daisy Patch SM hardware — sample rate, logging,
     *  SDRAM, spare gate_out_2, etc. all live here. */
    DaisyPatchSM hw;

    /** Panel buttons. Debounced in ProcessControls(); then use
     *  .Pressed() .RisingEdge() .FallingEdge() .TimeHeldMs() */
    Switch button_a; /**< freeze button (D10) */
    Switch button_b; /**< spare/reverse button (D1) */

    /** Panel LEDs (GPIO outputs) */
    GPIO led_time;
    GPIO led_freeze;

    /** Sets up the whole module. Call once, first thing in main(). */
    void Init()
    {
        hw.Init();
        led_time.Init(kPinLedTime, GPIO::Mode::OUTPUT);
        led_freeze.Init(kPinLedFreeze, GPIO::Mode::OUTPUT);
        /* 1000 Hz assumed for no-audio firmwares that poll in while(1);
         * StartAudio() below re-inits at the true callback rate. */
        button_a.Init(kPinButtonA, 1000.f);
        button_b.Init(kPinButtonB, 1000.f);
    }

    /** Starts audio AND re-inits the buttons at the real callback rate,
     *  so .TimeHeldMs() stays accurate even if you changed the block size.
     *  Call AFTER any hw.SetAudioBlockSize()/SetAudioSampleRate(). */
    void StartAudio(AudioHandle::AudioCallback cb)
    {
        button_a.Init(kPinButtonA, hw.AudioCallbackRate());
        button_b.Init(kPinButtonB, hw.AudioCallbackRate());
        hw.StartAudio(cb);
    }

    /** Reads all knobs/CVs and debounces both buttons.
     *  Call ONCE per audio block (or once per while(1) iteration). */
    void ProcessControls()
    {
        hw.ProcessAllControls();
        button_a.Debounce();
        button_b.Debounce();
    }

    // --- panel readings -------------------------------------------------

    /** Raw knob reading — NO clamp, NO scale. On bipolar inputs (TIME, FBK)
     *  this goes below 0 / above what a 3.3V pot can reach, which is exactly
     *  what you want for hardware testing and calibration. */
    float KnobRaw(Param p) { return hw.GetAdcValue(kKnobAdc[p]); }

    /** Knob position only, 0..1 */
    float Knob(Param p) { return Clamp01(KnobRaw(p) * kKnobScale[p]); }

    /** CV jack only, -1..1 (bipolar) */
    float Cv(Param p) { return hw.GetAdcValue(kCvAdc[p]); }

    /** The one you usually want: knob + CV jack, clamped to 0..1.
     *  CV jacks are bipolar, so negative CV pulls the value down. */
    float Value(Param p) { return Clamp01(Knob(p) + Cv(p)); }

    // --- gates ----------------------------------------------------------

    bool ClkIn()      { return hw.gate_in_1.State(); } /**< clock jack level */
    bool ClkInTrig()  { return hw.gate_in_1.Trig(); }  /**< clock rising edge */
    bool FreezeGate() { return hw.gate_in_2.State(); } /**< freeze gate level */
    bool FreezeTrig() { return hw.gate_in_2.Trig(); }  /**< freeze rising edge */

    void SetClkOut(bool high) { dsy_gpio_write(&hw.gate_out_1, high); }

    // --- LEDs -----------------------------------------------------------

    void SetLedTime(bool on)   { led_time.Write(on); }
    void SetLedFreeze(bool on) { led_freeze.Write(on); }
};

} // namespace tissd
