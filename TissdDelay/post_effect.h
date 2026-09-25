/** post_effect.h — the swappable end-of-chain effect slot
 *
 *  THE CONTRACT
 *  ------------
 *  Any class that implements PostEffect can sit in the post-FX slot at the
 *  end of the TissdDelay signal chain:
 *
 *      audio in -> tape delay -> [MIX dry/wet] -> POST EFFECT -> out
 *
 *  Each effect gets THREE panel controls:
 *    - VERB knob -> dry/wet crossfade. Handled BY THE FIRMWARE, not by your
 *      class: your Process() always returns the 100% wet signal and the
 *      wrapper crossfades. This guarantees "knob at 0 = bit-exact dry" for
 *      every effect, for free — you can't get it wrong.
 *    - SIZE knob -> SetParam(), your effect's one macro parameter
 *      (size for the reverb, rate for a chorus, pitch for a shifter, ...).
 *      Both SIZE knob and its CV jack are already summed and clamped 0..1.
 *    - button B (tap) -> SetAlt(), your effect's mode toggle (plate<->
 *      shimmer on the stock reverb; whatever you like on yours). Optional:
 *      the base class provides a no-op, so existing effects still compile.
 *      Note button B LONG-press is owned by the firmware (reverse toggle)
 *      and never reaches the slot.
 *
 *  TO WRITE A NEW EFFECT
 *  ---------------------
 *  1. Copy the template below into a new header (e.g. my_fx.h).
 *  2. If you need big buffers, keep them as members — the slot storage
 *     is in the 64 MB SDRAM.
 *  3. In TissdDelay.cpp, find the POST-EFFECT SLOT section and change
 *     the #include + the `using FxType = ...` line. Done.
 *
 *  (The slot is constructed with placement new in main() AFTER the SDRAM
 *  controller is started — a class with constructors/virtuals placed in
 *  SDRAM as a plain global would write to dead memory at boot and hang
 *  the chip. The raw-bytes + placement-new pattern avoids that.)
 *
 *  MINIMAL TEMPLATE
 *  ----------------
 *  class MyFx : public tissd::PostEffect
 *  {
 *    public:
 *      void Init(float sample_rate) override { sr_ = sample_rate; }
 *      void SetParam(float p) override
 *      {
 *          // p = SIZE knob 0..1, already smoothed per block by firmware?
 *          // NO — it's the raw knob+CV value; smooth here if needed.
 *          macro_ = p;
 *      }
 *      void Process(float inL, float inR, float& outL, float& outR) override
 *      {
 *          outL = inL * macro_;   // 100% WET — firmware does the dry/wet
 *          outR = inR * macro_;
 *      }
 *    private:
 *      float sr_ = 48000.f, macro_ = 0.f;
 *  };
 *
 *  NOTES
 *  -----
 *  - Process() is called once per sample inside the audio callback —
 *    no malloc, no blocking, keep it deterministic.
 *  - SetParam() is called once per audio BLOCK (before the sample loop).
 *  - Init() is called once at startup, after panel.Init() — the sample
 *    rate passed in is the real one (48 kHz default).
 *  - Virtual dispatch costs a few cycles per sample — irrelevant next to
 *    any real DSP body, and it keeps swapping dead simple.
 */

#pragma once

namespace tissd
{
class PostEffect
{
  public:
    virtual ~PostEffect() {}

    /** called once at startup with the true sample rate */
    virtual void Init(float sample_rate) = 0;

    /** the SIZE knob (knob + CV, clamped 0..1) — your macro parameter.
     *  Called once per audio block. */
    virtual void SetParam(float p) = 0;

    /** button B tap — your mode toggle (plate<->shimmer, ...).
     *  Default: ignored, so effects that don't need it compile as-is. */
    virtual void SetAlt(bool alt) {}

    /** process one sample frame; write the 100% WET signal to outL/outR.
     *  The firmware crossfades dry<->wet with the VERB knob outside. */
    virtual void Process(float inL, float inR, float& outL, float& outR) = 0;
};

} // namespace tissd
