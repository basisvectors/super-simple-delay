/** ti_voice.h — the mode/voice interface for Super Simple Osc
 *
 *  The module hosts three sound engines ("voices") that share one panel.
 *  Everything a voice can see about the outside world arrives in a Ctl
 *  struct once per audio block; everything it produces comes out of
 *  Process(), one sample at a time.
 *
 *  Deliberately NO rosic/daisysp types here: this header is included by the
 *  main firmware, and rosic leaks macros (PI, TINY, INF, ...) that we don't
 *  want in the panel code. Each voice's real implementation lives in its own
 *  .cpp behind a factory function.
 */

#pragma once

#include <stddef.h>
#include <math.h>

namespace ti
{
/** Six knobs, indexed with tissd::Param (MIX, TIME, FBK, VERB, SIZE, LPF). */
static const int kNumKnobs = 6;

/** Panel knob order — same values as tissd::Param, named here so the engines
 *  can index Ctl::p / Ctl::alt without pulling in the panel header. */
enum Knob
{
    K_MIX = 0, /**< top row, the lone knob */
    K_TIME,    /**< middle row, left  */
    K_FBK,     /**< middle row, right */
    K_VERB,    /**< bottom row, left   */
    K_SIZE,    /**< bottom row, middle */
    K_LPF      /**< bottom row, right  */
};

/** Three control layers per mode: the plain knobs, "hold the left button",
 *  and "hold the right button". Tapping the right button still cycles modes —
 *  only a hold opens the second shift layer. */
enum Layer
{
    LAYER_BASE = 0,
    LAYER_SHIFT,  /**< hold button A (left)  */
    LAYER_SHIFT2, /**< hold button B (right) */
    NUM_LAYERS
};

/** Everything the panel knows, handed to the active voice once per block. */
struct Ctl
{
    float sr; /**< audio sample rate */

    float p[kNumKnobs];    /**< base-layer knob values + CV, 0..1 */
    float alt[kNumKnobs];  /**< hold-left layer, 0..1 (no CV) */
    float alt2[kNumKnobs]; /**< hold-right layer, 0..1 (no CV) */

    float note; /**< pitch as a float MIDI note number (V/OCT + tune) */

    bool gate;      /**< gate level: the jack OR a manual button tap */
    bool gate_jack; /**< the clk_in jack alone — no manual tap mixed in, so a
                     *   voice can tell "a cable is patched" from "someone
                     *   pressed the button". Latching on `gate` instead is
                     *   what silenced the drone after a single test tap. */
    bool gate_on;  /**< gate went high during this block */
    bool gate_off; /**< gate went low during this block */
    bool accent;   /**< accent jack level (freeze_gate) */

    bool shift; /**< button A held — the alt layer is showing */
};

/** A sound engine. One instance per mode, all constructed at boot and kept
 *  alive, so switching modes is instant and stateful.
 *
 *  No virtual destructor on purpose: voices are placement-new'd into SDRAM
 *  arenas and never destroyed, and a virtual dtor would drag in operator
 *  delete, which the Daisy has no heap for. */
class Voice
{
  public:
    /** One-time setup. SDRAM is already up when this is called. */
    virtual void Init(float sr) = 0;

    /** Power-on knob positions for one layer, as normalised 0..1 values.
     *  Writes kNumKnobs floats. Used by the soft-takeover param bank so a
     *  mode starts from musical values instead of wherever the pots sit. */
    virtual void Defaults(int layer, float* out) const = 0;

    /** Which knob's CV jack is stolen for V/OCT in this mode (a tissd::Param
     *  index), or -1 if none. That jack is NOT summed into its knob. */
    virtual int VoctChannel() const = 0;

    /** Called once per audio block, before the sample loop. */
    virtual void SetControls(const Ctl& c) = 0;

    /** Called once per sample. Mono voices write the same value to both. */
    virtual void Process(float& out_l, float& out_r) = 0;

    /** Called when this mode is left (silence any held note). */
    virtual void Release() {}
};

// ---------------------------------------------------------------------------
// Small mapping helpers, shared by the voices.
// ---------------------------------------------------------------------------

inline float Clamp01f(float x)
{
    return x < 0.f ? 0.f : (x > 1.f ? 1.f : x);
}

/** Linear map of a 0..1 knob. */
inline float MapLin(float x, float lo, float hi)
{
    return lo + Clamp01f(x) * (hi - lo);
}

/** Exponential map of a 0..1 knob (both bounds must be > 0). */
inline float MapExp(float x, float lo, float hi)
{
    return lo * powf(hi / lo, Clamp01f(x));
}

/** Inverse of MapExp — turns a value back into the 0..1 knob position that
 *  would produce it. Lets defaults be written in real units (ms, Hz). */
inline float UnmapExp(float v, float lo, float hi)
{
    return Clamp01f(logf(v / lo) / logf(hi / lo));
}

// ---------------------------------------------------------------------------
// Voice factories. Each one placement-news its voice into the caller's SDRAM
// arena and returns it, or nullptr if the arena is too small (the firmware
// turns that into a visible LED error code rather than a silent hard fault).
// ---------------------------------------------------------------------------

Voice* CreateDroneVoice(void* mem, size_t bytes);
Voice* CreateAcidVoice(void* mem, size_t bytes);
Voice* CreatePercVoice(void* mem, size_t bytes);

} // namespace ti
