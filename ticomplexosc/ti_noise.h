/** ti_noise.h — one noise source, morphed across three colours by one knob.
 *
 *  Shared by the drone and perc engines: brown gives body and rumble, pink
 *  sits in the middle, white is air and hats. Pink is Paul Kellet's economy
 *  filter, brown a leaky integrator; both are scaled to sit at roughly the
 *  same loudness as the white source, so the colour knob changes tone and not
 *  level. The ends of the knob are pure brown and pure white — only the
 *  adjacent pair is ever crossfaded.
 */

#pragma once

#include "daisysp.h"

namespace ti
{
class ColourNoise
{
  public:
    void Init()
    {
        src_.Init();
        b0_ = b1_ = b2_ = 0.f;
        brown_          = 0.f;
    }

    /** colour: 0 = brown, 0.5 = pink, 1 = white */
    float Process(float colour)
    {
        float w = src_.Process();

        b0_ = 0.99765f * b0_ + w * 0.0990460f;
        b1_ = 0.96300f * b1_ + w * 0.2965164f;
        b2_ = 0.57000f * b2_ + w * 1.0526913f;
        float pink = (b0_ + b1_ + b2_ + w * 0.1848f) * 0.11f;

        brown_      = (brown_ + 0.02f * w) / 1.02f;
        float brown = brown_ * 3.5f;

        if(colour < 0.5f)
        {
            float f = colour * 2.f;
            return brown + f * (pink - brown);
        }
        float f = (colour - 0.5f) * 2.f;
        return pink + f * (w - pink);
    }

  private:
    daisysp::WhiteNoise src_;
    float               b0_, b1_, b2_;
    float               brown_;
};

} // namespace ti
