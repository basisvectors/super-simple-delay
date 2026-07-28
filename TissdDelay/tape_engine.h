/** tape_engine.h — modeled tape delay engine for the tissd module
 *
 *  Ported from the gen~ "Magnetic" tape model (gentildacode.cpp, pulled from
 *  the M4L device). What is carried over from the gen code:
 *
 *   - tnhLam() tanh-Lambert tape saturation in the record path
 *   - input envelope follower -> saturation drive (AGC) + post-compensation
 *     (gen: p_Env / p_SlideLite + the 'amp simulation' stage, simplified to
 *     one fixed 'character' setting)
 *   - '201' trap-filter topology in the loop: one-pole LP -> intentionally
 *     'wrong' one-pole HP (gen line ~300) -> hysteresis duck -> softStatic
 *     limiter -> DC block
 *   - hysteresis ducking (gen: feederCompression): fast-attack/slow-release
 *     envelope of the input attenuates the echoes, so repeats hide under
 *     loud program material like real tape
 *   - feedback intensity up to 1.333 (self-oscillation), bounded by the
 *     saturator so it cannot run away
 *   - wow (slow sine) + flutter (smoothed noise) read-position modulation,
 *     both killed during freeze, exactly like gen ('Flutter = H ? 0 : ...')
 *
 *  Fixes vs the old TapeDelay.cpp port:
 *   1. Freeze needs no magic 0.85 'gain stability fix': freeze crossfades the
 *      loop gain to 0.9995 and the amp-sim drive out of the loop — stable by
 *      construction, and the loop keeps aging (darkening) musically.
 *   2. Freeze no longer forces full wet — the MIX knob stays functional.
 *   3. Reverse = true backward playback of the tape via two read heads half a
 *      loop apart with sin^2 windows (they sum to 1). Reversed echoes start
 *      the instant you engage it — the old fw fed back silence for up to
 *      2.5 s while a dedicated reverse buffer filled, and burned 2.8 MB of
 *      SDRAM on those buffers. This uses zero extra memory.
 *   4. Wow/flutter actually implemented (old README advertised it; the old
 *      code had none).
 *
 *  One delay line per channel serves every read head (forward + the reverse
 *  pair) — DaisySP DelayLine::ReadHermite reads any float offset behind the
 *  write pointer.
 *
 *  The engine object is huge (two 5 s delay lines) — declare it in SDRAM:
 *      TapeEngine DSY_SDRAM_BSS tape;
 */

#pragma once

#include "daisysp.h"

namespace tissd
{
/* contained in this namespace — keeps the DSP code readable (same pattern
 * as tissd.h) */
using namespace daisysp;

constexpr int    kTapeSampleRate = 48000;
constexpr float  kTapeMaxSeconds = 5.0f;
constexpr size_t kTapeMaxSamps
    = static_cast<size_t>(kTapeSampleRate * kTapeMaxSeconds); /* 240000 */

class TapeEngine
{
  public:
    TapeEngine() {}

    /** sr must be 48000 (buffers are sized for it); call once at startup */
    void Init(float sr)
    {
        sr_ = sr;
        line_[0].Init();
        line_[1].Init();
        /* filter states are zeroed by BSS; just seed the smoothing targets */
        delay_samps_ = target_delay_samps_ = 24000.f;
        fb_gain_                             = 0.f;
        cutoff_                              = 4000.f;
        rng_                                 = 0x2F6E2B1u;
    }

    // --- control setters (call once per audio block) -----------------------

    /** delay time in samples, clamped to the buffer */
    void SetDelaySamps(float s)
    {
        target_delay_samps_ = fclamp(s, 480.f, (float)kTapeMaxSamps - 64.f);
    }
    /** feedback knob 0..1. Pow 1.5 taper: the first ~60% is fine-grained
     *  musical repeats, runaway self-oscillation lives at the top ~10%
     *  (ceiling 1.2; gen ran a flat 1.333 which ran away way too early) */
    void SetFeedback(float fb)
    {
        target_fb_gain_ = powf(fclamp(fb, 0.f, 1.f), 1.5f) * 1.2f;
    }
    /** loop LP cutoff in Hz (already including any freqatten scaling) */
    void SetCutoff(float hz) { target_cutoff_ = fclamp(hz, 60.f, 19000.f); }
    void SetFreeze(bool f) { freeze_ = f; }
    void SetReverse(bool r) { reverse_ = r; }

    // --- per-sample processing ----------------------------------------------

    void Process(float inL, float inR, float& wetL, float& wetR)
    {
        /* smooth controls (gen used rsmooth 0.1247s for delay time) */
        fonepole(delay_samps_, target_delay_samps_, 0.00012f);
        fonepole(fb_gain_, target_fb_gain_, 0.0005f);
        fonepole(cutoff_, target_cutoff_, 0.0005f);
        fonepole(rev_xfade_, reverse_ ? 1.f : 0.f, 0.0008f); /* ~26ms */
        fonepole(freeze_amt_, freeze_ ? 1.f : 0.f, 0.001f);

        /* input envelope -> AGC (gen: p_Env + amp sim stage). Loud input
         * drives the saturator harder; post gain compensates — transient
         * squash of a tape machine. Attack ~10ms, release ~200ms. */
        float follow = fclamp(fabsf(inL + inR) * 1.2f, 0.f, 1.f);
        float es     = follow - env_;
        env_ += (follow > env_) ? es * kEnvAttack : es * kEnvRelease;
        float agc    = env_ * 0.72f + 0.80f;         /* 0.80 .. 1.52 */
        float compen = fminf(1.0f / agc, 1.0f); /* trim only, never boost */

        /* freeze: mute input, lock loop gain near unity, and crossfade the
         * AGC drive AND the drive constant out so the loop passes through
         * untouched and can't creep loud (fix #1) */
        float frz       = freeze_amt_;
        float loop_gain = fb_gain_ * (1.f - frz) + 0.9995f * frz;
        float in_gain   = 1.f - frz;
        float drive     = kDrive * (1.f - frz) + frz;
        agc             = agc * (1.f - frz) + frz;
        compen          = compen * (1.f - frz) + frz;

        /* wow + flutter (gen kills all mechanical modulation in Hold) */
        float modL = 0.f, modR = 0.f;
        if(frz < 0.01f)
        {
            wow_ph_ += kWowRate / sr_;
            if(wow_ph_ >= 1.f)
                wow_ph_ -= 1.f;
            /* flutter = heavily smoothed noise (gen took a noise input) */
            float noise = (float)(rng_ = rng_ * 1664525u + 1013904223u);
            flutter_ += kFlutLp * ((noise * 4.6566129e-10f) - flutter_);
            float wow  = sinf(wow_ph_ * TWOPI_F);
            float wowq = sinf(wow_ph_ * TWOPI_F + 1.5707963f); /* quad for R */
            modL       = wow * kWowDepth + flutter_ * kFlutDepth;
            modR       = wowq * kWowDepth - flutter_ * kFlutDepth;
        }

        wetL = ProcessChannel(ch_[0],
                              line_[0],
                              inL * in_gain,
                              loop_gain,
                              agc,
                              compen,
                              drive,
                              delay_samps_ + modL);
        wetR = ProcessChannel(ch_[1],
                              line_[1],
                              inR * in_gain,
                              loop_gain,
                              agc,
                              compen,
                              drive,
                              delay_samps_ + modR);
    }

  private:
    /* gen: tnhLam — tanh Lambert approximation, the main tape saturation */
    static inline float tnhLam(float x)
    {
        float x2 = x * x;
        float a  = (((x2 + 378.f) * x2 + 17325.f) * x2 + 135135.f) * x;
        float b  = ((28.f * x2 + 3150.f) * x2 + 62370.f) * x2 + 135135.f;
        return fclamp(a / b, -1.f, 1.f);
    }

    /* gen: softStatic — processes at 1, limits gently above */
    static inline float softStatic(float x)
    {
        if(x > 1.f)
            return (1.f - 4.f / (x + 3.f)) * 4.f + 1.f;
        if(x < -1.f)
            return (1.f + 4.f / (x - 3.f)) * -4.f - 1.f;
        return x;
    }

    struct FilterState
    {
        float lp = 0.f;    /* 201 lowpass stage */
        float hp = 0.f;    /* 147Hz 'wrong' highpass stage */
        float dcx = 0.f;   /* DC blocker */
        float dcy = 0.f;
        float duck = 0.f;  /* hysteresis envelope */
        float rp = 0.f;    /* reverse head phase */
        float fb = 0.f;    /* feedback sample carried to next process call */
    };

    float ProcessChannel(FilterState&     c,
                         DelayLine<float, kTapeMaxSamps>& line,
                         float           in,
                         float           loop_gain,
                         float           agc,
                         float           compen,
                         float           drive,
                         float           dtime)
    {
        /* RECORD (gen: saturation stage) — input + feedback through tnhLam.
         * Net small-signal record gain is ~0.9 (agc*drive*compen at rest),
         * so repeats never come back hotter than they went in; the saturator
         * bounds the loop even above-unity feedback, so runaway is musical. */
        float wd  = in + c.fb * loop_gain;
        float sat = tnhLam(wd * agc * drive) * compen;
        line.Write(sat);

        /* PLAY HEAD 1 (gen: 'real' Tape Head 1, always on, always forward) */
        float fwd = line.ReadHermite(dtime);

        /* REVERSE — two heads half a loop apart, sin^2 windows (fix #3).
         * Offset behind the write pointer ramps 2..D, so each head sweeps
         * backward through the last D samples = reversed playback at 1x. */
        float tap = fwd;
        if(rev_xfade_ > 0.001f)
        {
            float inc = 1.f / dtime;
            c.rp += inc;
            if(c.rp >= 1.f)
                c.rp -= 1.f;
            float p2 = c.rp + 0.5f;
            if(p2 >= 1.f)
                p2 -= 1.f;
            float w1 = sinf(c.rp * PI_F);
            w1 *= w1;
            float w2 = sinf(p2 * PI_F);
            w2 *= w2;
            float rev = line.ReadHermite(2.f + c.rp * dtime) * w1
                        + line.ReadHermite(2.f + p2 * dtime) * w2;
            tap = fwd + (rev - fwd) * rev_xfade_;
        }

        /* TRAP FILTERS, '201' topology (gen lines ~1102-1110):
         * one-pole LP -> intentionally 'wrong' one-pole HP (lp - x) */
        float cf = fclamp(sinf(cutoff_ * TWOPI_F / sr_), 0.00001f, 0.99999f);
        c.lp += cf * (tap - c.lp);
        float ch = fclamp(sinf(147.f * TWOPI_F / sr_), 0.00001f, 0.99999f);
        c.hp += ch * (c.lp - c.hp);
        float y = c.hp - c.lp; /* the 'wrong' highpass — kept on purpose */

        /* HYSTERESIS DUCKING (gen: feederCompression, attack .001 /
         * release .0002): loud input hides the echoes */
        float ae = fabsf(in);
        float ds = ae - c.duck;
        c.duck += (ae > c.duck) ? ds * 0.001f : ds * 0.0002f;
        y *= 1.f - c.duck * 0.5f;

        /* limit + DC block (gen order: softStatic -> dcblock) */
        y      = softStatic(y);
        float dc = y - c.dcx + 0.995f * c.dcy;
        c.dcx  = y;
        c.dcy  = dc;
        y      = dc;

        c.fb = y; /* gen: FeedbackLeft = OutLeft — post-filter feedback */
        return y;
    }

    DelayLine<float, kTapeMaxSamps> line_[2]; /* the tape */
    FilterState                     ch_[2];

    float sr_ = 48000.f;

    /* smoothed controls */
    float target_delay_samps_ = 24000.f, delay_samps_ = 24000.f;
    float target_fb_gain_ = 0.f, fb_gain_ = 0.f;
    float target_cutoff_ = 4000.f, cutoff_ = 4000.f;
    float rev_xfade_ = 0.f, freeze_amt_ = 0.f;
    bool  freeze_ = false, reverse_ = false;

    /* envelope follower */
    float env_ = 0.f;
    static constexpr float kEnvAttack  = 1.f / 480.f;  /* ~10ms  @48k */
    static constexpr float kEnvRelease = 1.f / 9600.f; /* ~200ms @48k */

    /* record drive into the saturator (was 1.3 — ran the whole loop hot) */
    static constexpr float kDrive = 1.15f;

    /* wow & flutter */
    float wow_ph_ = 0.f, flutter_ = 0.f;
    uint32_t rng_ = 1;
    static constexpr float kWowRate   = 0.5f;  /* Hz */
    static constexpr float kWowDepth  = 36.f;  /* samples (~0.75ms) */
    static constexpr float kFlutLp    = 0.002f;
    static constexpr float kFlutDepth = 14.f;  /* samples */
};

} // namespace tissd
