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
 *  Performance gestures added on top of the gen~ port:
 *
 *   - SWELL (button A, momentary): dub-style feedback swell. Uses the same
 *     unity-record-path trick as freeze (loop gain -> 0.9995, AGC drive
 *     faded out) but does NOT mute the input — phrases keep writing into a
 *     loop that no longer decays, so layers stack and the saturator is the
 *     only ceiling. Fast attack (~12 ms) to grab the loop, slow release
 *     (~140 ms) to hand it back to the FBK knob gently.
 *   - STUTTER (freeze-gate jack, while high): the tape HALTS (write pointer
 *     freezes) and the last [current delay time] of material loops. Slice =
 *     delay time, so the TIME knob sets loop length AND repeat rate live;
 *     when clocked, the divided time gives musical phrase lengths,
 *     Microcosm-style. De-clicked three ways: (1) the loop plays through
 *     TWO sin^2-windowed heads half a slice apart, windows summing to 1 —
 *     every wrap (the splice) happens at zero gain under the other head's
 *     full-gain middle, same trick as the reverse heads, so there's no
 *     per-loop click and no level dip; (2) engage crossfades over ~4 ms
 *     from the freeze-framed play head; (3) release fades over ~15 ms back
 *     to the live head while the stutter heads drift out at 1x.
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
    /** swell = momentary dub-style feedback jump (button A hold): loop gain
     *  to ~100% with a unity record path while the input KEEPS writing */
    void SetSwell(bool s) { swell_ = s; }
    /** stutter = gate-held loop of the most recent delay-time of tape (the
     *  freeze-gate jack). Halts the write pointer; slice = current delay
     *  time, so knob moves resize the loop live */
    void SetStutter(bool s) { stutter_ = s; }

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

        /* freeze + swell: freeze mutes the input and locks the loop; swell
         * (momentary, button A) jumps the loop to ~100% with the same unity
         * record path but keeps the input WRITING — layers stack into a
         * growing, saturating loop (fix #1 trick, performance edition).
         * Asymmetric smoothing: grab fast (~12ms), release slow (~140ms). */
        float swt = swell_ ? 1.f : 0.f;
        float sds = swt - swell_amt_;
        swell_amt_ += (swt > swell_amt_) ? sds * kSwellAtk : sds * kSwellRel;

        float frz       = freeze_amt_;
        float uni       = fmaxf(frz, swell_amt_); /* unity record-path amt */
        float loop_gain = fb_gain_ * (1.f - uni) + 0.9995f * uni;
        float in_gain   = 1.f - frz; /* freeze mutes input; swell does not */
        float drive     = kDrive * (1.f - uni) + uni;
        agc             = agc * (1.f - uni) + uni;
        compen          = compen * (1.f - uni) + uni;

        /* wow + flutter (gen kills all mechanical modulation in Hold; we
         * also kill it in stutter — the slice head reads a clean offset) */
        float modL = 0.f, modR = 0.f;
        if(frz < 0.01f && !stutter_)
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

        /* stutter (freeze-gate jack, while high): the tape HALTS — no
         * writes, so offsets behind the frozen write pointer are fixed —
         * and TWO heads loop the last D samples (= current delay time) in
         * chronological order, half a slice apart, with sin^2 windows that
         * sum to 1: each head's wrap (the splice) lands at window 0, under
         * the other head's full-gain middle — no per-loop click, no level
         * dip. D tracks the smoothed delay time, so the TIME knob resizes
         * the slice (and the repeat rate) while the gate is held. */
        float sta = stutter_ ? 1.f : 0.f;
        float tds = sta - stutter_amt_;
        stutter_amt_ += (sta > stutter_amt_) ? tds * kStutAtk : tds * kStutRel;

        if(stutter_)
        {
            if(!stutter_was_)
                stut_ph_ = 0.f;
            float D   = delay_samps_;
            stut_ph_ += 1.f / D;
            if(stut_ph_ >= 1.f)
                stut_ph_ -= 1.f;
            float p2 = stut_ph_ + 0.5f;
            if(p2 >= 1.f)
                p2 -= 1.f;
            stut_off1_ = 2.f + (1.f - stut_ph_) * (D - 2.f);
            stut_off2_ = 2.f + (1.f - p2) * (D - 2.f);
            float w1   = sinf(stut_ph_ * PI_F);
            stut_w1_   = w1 * w1;
            float w2   = sinf(p2 * PI_F);
            stut_w2_   = w2 * w2;
        }
        stutter_was_ = stutter_;
        /* on release the offsets/windows stay latched: the heads keep
         * reading (now chasing the moving write pointer, so they drift out
         * of the slice at 1x) while stutter_amt_ fades them to zero */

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
        /* RECORD (gen: saturation stage) — input + feedback through
         * tnhLam. Skipped while the tape is halted (stutter): the write
         * pointer freezes, so the slice behind it stays put. Net
         * small-signal record gain is ~0.9 (agc*drive*compen at rest), so
         * repeats never come back hotter than they went in; the saturator
         * bounds the loop even above-unity feedback, so runaway is
         * musical. */
        if(!stutter_)
        {
            float wd  = in + c.fb * loop_gain;
            float sat = tnhLam(wd * agc * drive) * compen;
            line.Write(sat);
        }

        /* PLAY HEAD 1 (gen: 'real' Tape Head 1, always on, forward). On a
         * halted tape this reads the same sample every time — a DC
         * freeze-frame, which only sounds through the engage fade. */
        float fwd = line.ReadHermite(dtime);

        /* REVERSE — two heads half a loop apart, sin^2 windows (fix #3).
         * Offset behind the write pointer ramps 2..D, so each head sweeps
         * backward through the last D samples = reversed at 1x. */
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

        /* STUTTER — the sin^2-windowed looping pair, blended over the
         * normal tap by the engage/release fade (stutter_amt_). Still
         * runs through the shared tone / duck / limit chain below so
         * stutters keep the tape voice; ducking stays live, so loops
         * duck under fresh playing. */
        if(stutter_amt_ > 0.0005f)
        {
            float stut = line.ReadHermite(stut_off1_) * stut_w1_
                         + line.ReadHermite(stut_off2_) * stut_w2_;
            tap = tap * (1.f - stutter_amt_) + stut * stutter_amt_;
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

    /* performance gestures */
    bool  swell_ = false, stutter_ = false, stutter_was_ = false;
    float swell_amt_ = 0.f, stut_ph_ = 0.f;
    /* stutter blend + latched head state (offsets/windows latch on release
     * so the fade-out reads a coherent slice while the tape resumes) */
    float stutter_amt_ = 0.f;
    float stut_off1_ = 2.f, stut_off2_ = 2.f;
    float stut_w1_ = 0.f, stut_w2_ = 0.f;
    static constexpr float kSwellAtk = 1.f / 576.f;  /* ~12ms  @48k */
    static constexpr float kSwellRel = 1.f / 6720.f; /* ~140ms @48k */
    static constexpr float kStutAtk  = 1.f / 72.f;   /* ~1.5ms @48k */
    static constexpr float kStutRel  = 1.f / 288.f;  /* ~6ms   @48k */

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
