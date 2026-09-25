/** space_reverb.h — algorithmic "space" reverb for the tissd module
 *
 *  Dattorro-plate-derived topology (1997 figure-8 tank), scaled from the
 *  paper's 29761 Hz constants to 48 kHz:
 *
 *      in -> bandwidth LP -> predelay -> 4 series allpasses (input diffusion)
 *         -> L tank half <-> R tank half (cross-coupled figure-8)
 *         -> 7-tap decorrelated stereo output matrix
 *
 *  Each tank half: modulated allpass -> delay -> damping LP -> x decay
 *               -> allpass -> delay -> 40Hz HP -> x decay -> cross to other
 *  The modulated allpasses (two LFOs, 0.5/0.7 Hz) smear the tail pitch so
 *  it never rings metallic — this is the 'out of this world' ingredient.
 *
 *  SIZE knob (SetSize, call per block):
 *    - scales every tank length  x0.7 .. x1.6  (glides, Lexicon-style morph)
 *    - decay 0.45 .. 0.995 per half-loop       (small room -> near-infinite)
 *    - predelay 8 .. 68 ms, damping 8.5k .. 3.5k Hz (bigger = darker)
 *
 *  ALT mode (button B, SetAlt): SHIMMER. The tank ends feed an octave-up
 *  grain shifter (two Hann-windowed heads per side, quarter-phase offset
 *  between L and R for decorrelation; window slides at 1x while the reads
 *  sweep it at 2x = +12 semitones), and the shifted grains are injected
 *  back into BOTH tank inputs. Each round trip re-pitches the tail upward,
 *  so the shimmer blooms instead of just sitting on top. A 6 kHz one-pole
 *  LP on the shifted path keeps the octave silky, and the tank's own
 *  damping + 40 Hz HP bound the build-up. The toggle morphs over ~50 ms
 *  (no click), so plate and shimmer feel like one continuous instrument.
 *
 *  Output is bounded by tnhLam (|out| <= 1) — no makeup-gain clipping like
 *  the old firmware's fixed 2.5x reverb boost.
 *
 *  The object holds ~257 KB of buffers — declare it in SDRAM:
 *      SpaceReverb DSY_SDRAM_BSS reverb;
 */

#pragma once

#include "daisysp.h"
#include "post_effect.h"
#include <string.h> /* memset */

namespace tissd
{
using namespace daisysp; /* contained — same pattern as tissd.h */

class SpaceReverb : public PostEffect
{
  public:
    SpaceReverb() {}

    void Init(float sr) override
    {
        sr_ = sr;
        /* pool_ lives in SDRAM, which is NOLOAD — startup never zeroes it.
         * Finite boot garbage in the tank just decays away, but a NaN/Inf
         * bit pattern would recirculate forever (and NaN x 0 = NaN would
         * take the tank down even with shimmer off). Start clean. */
        memset(pool_, 0, sizeof(pool_));
        float* p = pool_;
        pre_.Bind(p, kPreMax);
        p += kPreMax;
        inAp_[0].Bind(p, 231);
        p += 231;
        inAp_[1].Bind(p, 175);
        p += 175;
        inAp_[2].Bind(p, 613);
        p += 613;
        inAp_[3].Bind(p, 449);
        p += 449;
        apfL1_.Bind(p, 1769);
        p += 1769;
        dL1_.Bind(p, 11498);
        p += 11498;
        apfL2_.Bind(p, 4653);
        p += 4653;
        dL2_.Bind(p, 9610);
        p += 9610;
        apfR1_.Bind(p, 2380);
        p += 2380;
        dR1_.Bind(p, 10893);
        p += 10893;
        apfR2_.Bind(p, 6861);
        p += 6861;
        dR2_.Bind(p, 8170);
        p += 8170;
        shimBuf_.Bind(p, kShimAlloc);
        p += kShimAlloc;
        /* (p - pool_) must stay <= kPoolSize — see static_assert below */

        /* neutral starting point */
        scale_ = target_scale_ = 1.15f;
        decay_ = target_decay_ = 0.72f;
        dampA_ = target_dampA_ = 0.55f;
        preLen_ = target_preLen_ = 38.f * 48.f;
        exc_ = target_exc_ = 22.f;
    }

    /** PostEffect slot: SIZE knob = reverb size */
    void SetParam(float p) override { SetSize(p); }

    /** PostEffect ALT (button B): shimmer on/off — morphs over ~50 ms */
    void SetAlt(bool on) override { target_shimmer_ = on ? 1.f : 0.f; }

    /** size 0..1 — call once per audio block (targets smooth per-sample) */
    void SetSize(float size)
    {
        size           = fclamp(size, 0.f, 1.f);
        target_scale_  = 0.7f + 0.9f * size;
        target_decay_  = 0.45f + powf(size, 1.3f) * 0.545f;
        float dampHz   = 8500.f - 5000.f * size;
        target_dampA_  = 1.f - expf(-TWOPI_F * dampHz / 48000.f);
        target_preLen_ = (8.f + 60.f * size) * 48.f; /* ms -> samples @48k */
        target_exc_    = 12.f + 20.f * size;
    }

    void Process(float inL, float inR, float& outL, float& outR) override
    {
        /* smooth size-derived params (slow: delay-length morphs glide) */
        fonepole(scale_, target_scale_, 0.0002f);
        fonepole(decay_, target_decay_, 0.0002f);
        fonepole(dampA_, target_dampA_, 0.0002f);
        fonepole(preLen_, target_preLen_, 0.0002f);
        fonepole(exc_, target_exc_, 0.0002f);
        fonepole(shimmer_amt_, target_shimmer_, 0.0004f); /* ~50 ms morph */

        /* input: mono sum, bandwidth limit, predelay, 4x input diffusion */
        float in = (inL + inR) * 0.5f;
        bw_ += kBwCoef * (in - bw_);
        pre_.Write(bw_);
        float d = pre_.Read(preLen_);
        d       = Apf(inAp_[0], d, 0.75f, 229.f);
        d       = Apf(inAp_[1], d, 0.75f, 173.f);
        d       = Apf(inAp_[2], d, 0.625f, 611.f);
        d       = Apf(inAp_[3], d, 0.625f, 447.f);
        d *= 0.5f; /* tank input headroom */

        /* tank LFOs for the modulated allpasses */
        float lfoL = sinf(phL_ * TWOPI_F);
        phL_ += 0.5f / sr_;
        if(phL_ >= 1.f)
            phL_ -= 1.f;
        float lfoR = sinf(phR_ * TWOPI_F);
        phR_ += 0.7f / sr_;
        if(phR_ >= 1.f)
            phR_ -= 1.f;

        float dL1len = kDL1 * scale_, dL2len = kDL2 * scale_;
        float dR1len = kDR1 * scale_, dR2len = kDR2 * scale_;

        /* shimmer feedback: previous sample's octave-up grains (LP'd),
         * injected into both tank inputs. Computed ONLY when shimmer is
         * (even barely) on: the plate path is then bit-exact the pre-
         * shimmer reverb, and a poisoned shifter state can never leak
         * through (NaN x 0 = NaN). The LP state self-heals if it ever
         * goes non-finite. */
        if(!(fabsf(shimLpL_) < 1e30f))
            shimLpL_ = 0.f;
        if(!(fabsf(shimLpR_) < 1e30f))
            shimLpR_ = 0.f;
        float shimFeedL = 0.f, shimFeedR = 0.f;
        if(shimmer_amt_ > 0.0001f)
        {
            shimFeedL = shimLpL_ * shimmer_amt_ * kShimFeed;
            shimFeedR = shimLpR_ * shimmer_amt_ * kShimFeed;
        }

        /* ---- left half ---- */
        float t = Apf(apfL1_, d + rEnd_ + shimFeedL, 0.7f, kAL1 * scale_ + lfoL * exc_);
        dL1_.Write(t);
        float x = dL1_.Read(dL1len);
        dampL_ += dampA_ * (x - dampL_);
        x = dampL_ * decay_;
        t = Apf(apfL2_, x, 0.5f, kAL2 * scale_);
        dL2_.Write(t);
        lEnd_ = HpL(dL2_.Read(dL2len)) * decay_;

        /* ---- right half ---- */
        t = Apf(apfR1_, d + lEnd_ + shimFeedR, 0.7f, kAR1 * scale_ + lfoR * exc_);
        dR1_.Write(t);
        x = dR1_.Read(dR1len);
        dampR_ += dampA_ * (x - dampR_);
        x = dampR_ * decay_;
        t = Apf(apfR2_, x, 0.5f, kAR2 * scale_);
        dR2_.Write(t);
        rEnd_ = HpR(dR2_.Read(dR2len)) * decay_;

        /* ---- shimmer grain shifter: tank ends -> octave up -> LP ----
         * Read offset ramps DOWN one window while the buffer slides forward,
         * so the grains play at 2x speed = +12 semitones. Two sin^2-windowed
         * heads per side (they sum to 1); the right side's heads sit a
         * quarter phase off the left's, so the octave is decorrelated
         * across the stereo field. Always computed (cheap) — the injection
         * above gates it, which keeps engage/disengage state-clean. */
        shimBuf_.Write((lEnd_ + rEnd_) * 0.5f);
        float w1 = sinf(phS_ * PI_F);
        w1 *= w1;
        float q = phS_ + 0.5f;
        if(q >= 1.f)
            q -= 1.f;
        float w2 = sinf(q * PI_F);
        w2 *= w2;
        float sL = shimBuf_.ReadCubic(1.f + (1.f - phS_) * kShimW) * w1
                   + shimBuf_.ReadCubic(1.f + (1.f - q) * kShimW) * w2;
        q = phS_ + 0.25f;
        if(q >= 1.f)
            q -= 1.f;
        float w3     = sinf(q * PI_F);
        w3 *= w3;
        float offR1  = 1.f + (1.f - q) * kShimW;
        q            = phS_ + 0.75f;
        if(q >= 1.f)
            q -= 1.f;
        float w4 = sinf(q * PI_F);
        w4 *= w4;
        float sR = shimBuf_.ReadCubic(offR1) * w3
                   + shimBuf_.ReadCubic(1.f + (1.f - q) * kShimW) * w4;
        phS_ += 1.f / kShimW;
        if(phS_ >= 1.f)
            phS_ -= 1.f;
        /* ~6 kHz one-pole: keeps the octave silky instead of fizzy */
        shimLpL_ += kShimLp * (sL - shimLpL_);
        shimLpR_ += kShimLp * (sR - shimLpR_);

        /* ---- 7-tap decorrelated output matrix (fractions of length) ---- */
        float sumL = dL1_.Read(dL1len * 0.447f) + dL2_.Read(dL2len * 0.0715f)
                     + dL2_.Read(dL2len * 0.799f) - dL2_.Read(dL2len * 0.513f)
                     - dR1_.Read(dR1len * 0.042f) - dR2_.Read(dR2len * 0.536f)
                     - dR2_.Read(dR2len * 0.287f);
        float sumR = dR1_.Read(dR1len * 0.474f) + dR2_.Read(dR2len * 0.095f)
                     + dR2_.Read(dR2len * 0.974f) - dR2_.Read(dR2len * 0.330f)
                     - dL1_.Read(dL1len * 0.075f) - dL2_.Read(dL2len * 0.719f)
                     - dL2_.Read(dL2len * 0.0325f);

        /* x2.0 into the soft bounder: the decorrelated tap sum is dense but
         * low-RMS — this puts the wet tail level on par with the delay.
         * (was x0.6, which sat the reverb way under the dry signal) */
        outL = tnhLam(sumL * 2.0f);
        outR = tnhLam(sumR * 2.0f);
    }

  private:
    /* bounded tanh (same Lambert approx as the tape model) — keeps the
     * wet output <= 1 no matter how hot the tank gets at huge decay */
    static inline float tnhLam(float x)
    {
        float x2 = x * x;
        float a  = (((x2 + 378.f) * x2 + 17325.f) * x2 + 135135.f) * x;
        float b  = ((28.f * x2 + 3150.f) * x2 + 62370.f) * x2 + 135135.f;
        return fclamp(a / b, -1.f, 1.f);
    }

    struct CircBuf
    {
        float* buf   = nullptr;
        int    alloc = 0;
        int    wp    = 0;

        void Bind(float* base, int n)
        {
            buf   = base;
            alloc = n;
            wp    = 0;
        }
        inline void Write(float x)
        {
            buf[wp] = x;
            wp      = (wp + 1 >= alloc) ? 0 : wp + 1;
        }
        /* linear-interp read `off` samples behind the last written sample;
         * valid for 0 <= off <= alloc-2 */
        inline float Read(float off) const
        {
            int   i  = (int)off;
            float fr = off - (float)i;
            int   p1 = wp - 1 - i;
            if(p1 < 0)
                p1 += alloc;
            int p2 = p1 - 1;
            if(p2 < 0)
                p2 += alloc;
            return buf[p1] + fr * (buf[p2] - buf[p1]);
        }
        /* Catmull-Rom cubic read — smoother resampling for the pitch
         * shifter (linear interp at 2x read speed sounds gritty);
         * valid for 0 <= off <= alloc-3 */
        inline float ReadCubic(float off) const
        {
            int   i  = (int)off;
            float fr = off - (float)i;
            int   p0 = wp - 1 - i;
            if(p0 < 0)
                p0 += alloc;
            int pm = p0 + 1;
            if(pm >= alloc)
                pm -= alloc;
            int p1 = p0 - 1;
            if(p1 < 0)
                p1 += alloc;
            int p2 = p1 - 1;
            if(p2 < 0)
                p2 += alloc;
            float xm = buf[pm], x0 = buf[p0], x1 = buf[p1], x2 = buf[p2];
            float c1 = 0.5f * (x1 - xm);
            float c2 = xm - 2.5f * x0 + 2.f * x1 - 0.5f * x2;
            float c3 = 0.5f * (x2 - xm) + 1.5f * (x0 - x1);
            return ((c3 * fr + c2) * fr + c1) * fr + x0;
        }
    };

    /* feedback allpass: read at off, write x+g*d, return d-g*w (|g|<1) */
    static inline float Apf(CircBuf& b, float x, float g, float off)
    {
        float d = b.Read(off);
        float w = x + g * d;
        b.Write(w);
        return d - g * w;
    }

    /* 40 Hz highpass in each tank loop — stops LF build-up at decay ~ 1 */
    inline float HpL(float x)
    {
        float y = x - hpxL_ + kHpCoef * hpyL_;
        hpxL_   = x;
        hpyL_   = y;
        return y;
    }
    inline float HpR(float x)
    {
        float y = x - hpxR_ + kHpCoef * hpyR_;
        hpxR_   = x;
        hpyR_   = y;
        return y;
    }

    static constexpr int   kPreMax    = 4801; /* 100 ms @48k */
    static constexpr int   kShimAlloc = 2048; /* shimmer shifter buffer */
    static constexpr int   kPoolSize  = 64192;

  private:
    /* base lengths @48k (Dattorro's 29761 Hz constants x 1.6128) */
    static constexpr float kAL1 = 1083.f, kDL1 = 7181.f, kAL2 = 2903.f,
                           kDL2 = 6001.f;
    static constexpr float kAR1 = 1465.f, kDR1 = 6803.f, kAR2 = 4283.f,
                           kDR2 = 5101.f;

    static constexpr float kBwCoef   = 0.73f;    /* ~10 kHz input LP */
    static constexpr float kHpCoef   = 0.9947f;  /* ~40 Hz loop HP */

    float pool_[kPoolSize]; /* all delay memory (object belongs in SDRAM) */

    CircBuf pre_, inAp_[4];
    CircBuf apfL1_, dL1_, apfL2_, dL2_;
    CircBuf apfR1_, dR1_, apfR2_, dR2_;
    CircBuf shimBuf_;

    float sr_ = 48000.f;

    /* size-derived params (targets + smoothed) */
    float target_scale_ = 1.15f, scale_ = 1.15f;
    float target_decay_ = 0.72f, decay_ = 0.72f;
    float target_dampA_ = 0.55f, dampA_ = 0.55f;
    float target_preLen_ = 1824.f, preLen_ = 1824.f;
    float target_exc_ = 22.f, exc_ = 22.f;

    /* tank state */
    float bw_ = 0.f, dampL_ = 0.f, dampR_ = 0.f;
    float lEnd_ = 0.f, rEnd_ = 0.f;
    float hpxL_ = 0.f, hpyL_ = 0.f, hpxR_ = 0.f, hpyR_ = 0.f;
    float phL_ = 0.f, phR_ = 0.37f;

    /* shimmer state */
    float target_shimmer_ = 0.f, shimmer_amt_ = 0.f;
    float phS_ = 0.f, shimLpL_ = 0.f, shimLpR_ = 0.f;
    /* grain window: sweep length inside kShimAlloc (keeps ReadCubic in
     * bounds); phase inc = 1/kShimW -> read speed exactly 2x = +12 st */
    static constexpr float kShimW    = 2040.f; /* ~42 ms grains */
    static constexpr float kShimFeed = 0.45f;  /* tank re-injection gain */
    static constexpr float kShimLp   = 0.54f;  /* ~6 kHz one-pole @48k */

    /* pool budget check: 4801+231+175+613+449+1769+11498+4653+9610+2380
     *                    +10893+6861+8170 + 2048 = 64153 <= kPoolSize */
    static_assert(64153 <= kPoolSize, "reverb pool overflow");
};

} // namespace tissd
