/** KnobTest.cpp — tissd knob range & LED PWM hardware test
 *
 *  Tests that every knob reaches 0% and 100% of its travel,
 *  and that both panel LEDs respond to software PWM (breathing).
 *  Audio passes through (in → out) while testing.
 *
 *  Workflow:
 *    1. Power on — both LEDs off, waiting for Button A.
 *    2. Press Button A — testing begins with knob 0 (MIX).
 *    3. Turn the current knob:
 *         0%   → left LED blinks  (B7)
 *         50%  → both LEDs blink
 *         100% → right LED blinks (B8)
 *    4. Press Button B — PWM breathing test (both LEDs fade up/down),
 *       then advance to the next knob.  After the last knob, return
 *       to idle.
 *
 *  LEDs are on hardware PWM pins B7 and B8 but this firmware uses
 *  software PWM (fast toggle in the main loop) so no timer setup is
 *  needed beyond what the GPIO class provides.
 */

#include "daisysp.h"
#include "../tissd.h"

using namespace daisy;
using namespace daisysp;
using namespace tissd;

// --- globals ---------------------------------------------------------------

Tissd panel;

enum State
{
    IDLE,
    TESTING,
};

/* Button edges detected in the audio callback, consumed in the main loop.
 *  Switch::RisingEdge() is only valid immediately after Debounce(), so
 *  we latch the event here and clear it after the main loop sees it. */
volatile bool btn_a_edge = false;
volatile bool btn_b_edge = false;

// --- audio callback --------------------------------------------------------

void AudioCallback(AudioHandle::InputBuffer  in,
                   AudioHandle::OutputBuffer out,
                   size_t                    size)
{
    panel.ProcessControls();

    if(panel.button_a.RisingEdge())
        btn_a_edge = true;
    if(panel.button_b.RisingEdge())
        btn_b_edge = true;

    for(size_t i = 0; i < size; i++)
    {
        out[0][i] = in[0][i];
        out[1][i] = in[1][i];
    }
}

// --- software PWM for LED breathing ----------------------------------------

/** PWM period in main-loop iterations.  The while(1) loop runs at
 *  MHz speeds (no heavy work), so 1000 iterations ≈ a few hundred µs
 *  per cycle — well above flicker fusion. */
static const int kPwmPeriod = 1000;

/** Returns true when the LED should be ON for the given brightness.
 *  brightness: 0.0 = always off, 1.0 = always on. */
static inline bool PwmStep(float brightness)
{
    static uint32_t cnt = 0;
    if(++cnt >= kPwmPeriod)
        cnt = 0;
    return cnt < (uint32_t)(brightness * kPwmPeriod);
}

// --- LED helpers -----------------------------------------------------------

/** Blink LEDs when knob is at exactly 0%, 50%, or 100%.
 *  Each target has a ±0.01 window.  Outside all windows → LEDs off.
 *  Blink rate: ~4 Hz (125 ms per half-cycle). */
static void ShowKnobOnLeds(float val)
{
    const float tol = 0.01f;
    bool at_zero  = val < tol;                 // 0%
    bool at_mid   = val > 0.5f - tol
                  && val < 0.5f + tol;         // 50%
    bool at_full  = val > 1.f - tol;           // 100%

    // 4 Hz blink: toggle every 125 ms
    bool blink = ((System::GetNow() / 125) & 1) != 0;

    if(at_zero)
    {
        panel.SetLedTime(blink);
        panel.SetLedFreeze(false);
    }
    else if(at_mid)
    {
        panel.SetLedTime(blink);
        panel.SetLedFreeze(blink);
    }
    else if(at_full)
    {
        panel.SetLedTime(false);
        panel.SetLedFreeze(blink);
    }
    else
    {
        panel.SetLedTime(false);
        panel.SetLedFreeze(false);
    }
}

/** Both LEDs breathe 0→1→0 over ~2 seconds (triangle wave).
 *  Blocks for the given number of milliseconds. */
static void BreatheLeds(uint32_t duration_ms)
{
    uint32_t start = System::GetNow();
    while(System::GetNow() - start < duration_ms)
    {
        float    t    = (float)(System::GetNow() - start) / (float)duration_ms;
        float    saw  = t - (int)t; // 0..1 sawtooth per cycle
        float    tri  = saw < 0.5f ? saw * 2.f : 2.f - saw * 2.f; // triangle
        bool     on   = PwmStep(tri);
        panel.led_time.Write(on);
        panel.led_freeze.Write(on);
    }
    panel.SetLedTime(false);
    panel.SetLedFreeze(false);
}

// --- main ------------------------------------------------------------------

int main(void)
{
    panel.Init();
    panel.StartAudio(AudioCallback);

    State state      = IDLE;
    int   param_idx  = 0;

    while(1)
    {
        switch(state)
        {
            // ----- waiting for user to start the test ----------------------
            case IDLE:
                panel.SetLedTime(false);
                panel.SetLedFreeze(false);
                if(btn_a_edge)
                {
                    btn_a_edge = false;
                    param_idx  = 0;
                    state      = TESTING;
                }
                break;

            // ----- testing one knob at a time ------------------------------
            case TESTING:
            {
                float val = panel.Knob((Param)param_idx);
                ShowKnobOnLeds(val);

                if(btn_b_edge)
                {
                    btn_b_edge = false;

                    // LED breathing test before moving on
                    BreatheLeds(2000);

                    param_idx++;
                    if(param_idx >= NUM_PARAMS)
                        state = IDLE; // all knobs tested
                }
            }
            break;
        }
    }
}
