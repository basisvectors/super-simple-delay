/** ti_params.h — soft-takeover knob bank
 *
 *  THE PROBLEM: six physical knobs have to serve 3 modes x 2 layers = 36
 *  parameters. The moment you switch mode or hold shift, every pot is
 *  pointing at the wrong value, and reading it directly would slam six
 *  parameters to whatever the pots happen to say.
 *
 *  THE FIX (catch-on-move): each slot remembers its own value. When a slot
 *  becomes active it is "unarmed" — the knob is ignored and the stored value
 *  stays put. As soon as you move that knob past kCatch (a few percent of
 *  travel) the slot arms and follows the pot from then on. So: nothing jumps,
 *  and anything you touch is immediately live.
 *
 *  Slots start at each voice's Defaults(). The exception is the slot you boot
 *  into (mode 0, base layer), which arms on the first block so the module is
 *  playable out of the box without wiggling all six knobs.
 */

#pragma once

#include "ti_voice.h"

namespace ti
{
static const int kNumModes = 3;

class ParamBank
{
  public:
    /** Movement (in knob travel, 0..1) needed to take over a slot. */
    static constexpr float kCatch = 0.02f;

    void Init()
    {
        for(int m = 0; m < kNumModes; m++)
            for(int l = 0; l < NUM_LAYERS; l++)
                for(int p = 0; p < kNumKnobs; p++)
                {
                    v_[m][l][p]     = 0.5f;
                    armed_[m][l][p] = false;
                }
        for(int p = 0; p < kNumKnobs; p++)
            ref_[p] = 0.f;
        last_mode_  = 0;
        last_layer_ = LAYER_BASE;
        primed_     = false;
    }

    /** Seed one slot's stored values (call once at boot, per mode/layer). */
    void SetDefaults(int mode, int layer, const float* vals)
    {
        for(int p = 0; p < kNumKnobs; p++)
            v_[mode][layer][p] = Clamp01f(vals[p]);
    }

    /** Once per block: hand in the six raw knob positions and the slot that
     *  is currently showing. */
    void Process(const float* knob, int mode, int layer)
    {
        if(!primed_)
        {
            /* first block ever: the boot slot takes the pots as they are */
            for(int p = 0; p < kNumKnobs; p++)
            {
                v_[mode][layer][p]     = knob[p];
                armed_[mode][layer][p] = true;
                ref_[p]                = knob[p];
            }
            last_mode_  = mode;
            last_layer_ = layer;
            primed_     = true;
            return;
        }

        if(mode != last_mode_ || layer != last_layer_)
        {
            /* New slot: freeze it until each knob is moved. A knob that
             * already agrees with the stored value takes over straight away,
             * so letting go of shift doesn't make you re-wiggle everything. */
            for(int p = 0; p < kNumKnobs; p++)
            {
                float d = knob[p] - v_[mode][layer][p];
                if(d < 0.f)
                    d = -d;
                armed_[mode][layer][p] = (d <= kCatch);
                ref_[p]                = knob[p];
            }
            last_mode_  = mode;
            last_layer_ = layer;
        }

        for(int p = 0; p < kNumKnobs; p++)
        {
            if(!armed_[mode][layer][p])
            {
                float d = knob[p] - ref_[p];
                if(d < 0.f)
                    d = -d;
                if(d > kCatch)
                    armed_[mode][layer][p] = true;
            }
            if(armed_[mode][layer][p])
                v_[mode][layer][p] = knob[p];
        }
    }

    /** Stored value of any slot, whether or not it is the one showing. */
    float Get(int mode, int layer, int p) const { return v_[mode][layer][p]; }

  private:
    float v_[kNumModes][NUM_LAYERS][kNumKnobs];
    bool  armed_[kNumModes][NUM_LAYERS][kNumKnobs];
    float ref_[kNumKnobs];
    int   last_mode_;
    int   last_layer_;
    bool  primed_;
};

} // namespace ti
