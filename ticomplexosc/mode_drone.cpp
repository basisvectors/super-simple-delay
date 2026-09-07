/** mode_drone.cpp — MODE 1 (STATE led OFF): additive drone voice
 *
 *  West-coast in shape: instead of taking harmonics away with a filter, this
 *  starts at a pure sine and ADDS them — an additive partial stack, then a
 *  Buchla-style wavefolder with a symmetry offset for the harmonics additive
 *  synthesis can't reach. There is no lowpass anywhere in the signal path.
 *
 *  Built to sit under an ambient bed: it ALWAYS sounds, on a V/OCT cable
 *  alone. The gate jack is deliberately ignored in this mode — nothing can
 *  silence it but the mode switch.
 *
 *  SIGNAL PATH
 *    3 x HarmonicOscillator<16>, slowly detuned against each other
 *      -> panned by WIDTH, summed
 *      -> smooth (sine) wavefolder, offset by SYMMETRY, which the drift LFO
 *         also pushes around in opposite directions per side
 *      -> MANGLE: bitcrush and sample-hold
 *      -> DAMP -> DC block -> LEVEL -> envelope
 *
 *  The partial stack is shaped by four controls that between them cover most
 *  static waveforms: TILT is the spectral slope (slope 1 ~ saw, 2 ~ triangle),
 *  PARTIALS is a soft limit on how far up the series goes, EVEN/ODD mutes the
 *  even harmonics for the hollow square/clarinet end, and BASE PARTIAL moves
 *  where the series starts — above 1 the fundamental is gone and what is left
 *  is a shifted cluster, hollow and bell-ish.
 *
 *  MANGLE replaces what used to be a noise layer. Bitcrush quantises the wave
 *  and sample-hold freezes it for a few samples at a time; MANGLE CHARACTER
 *  slides between the two, one end pure aliasing, the other pure quantisation.
 *  It sits after the folder so the fold stays smooth and the mangle is the
 *  last thing to happen, with DAMP on hand to take the top off.
 *
 *  PANEL — MODE 1
 *  --------------
 *  base layer          hold LEFT (A)          hold RIGHT (B)
 *    MIX   OCTAVE -3..+2  FINE TUNE +-1 st       GLIDE      0..4 s
 *    TIME  PARTIALS 1..16 EVEN/ODD               ATTACK     1ms..4 s
 *    FBK   MANGLE         MANGLE CHAR            DECAY      1ms..8 s
 *    VERB  FOLD           SYMMETRY               DAMP
 *    SIZE  DRIFT          DRIFT RATE             BASE PARTIAL 1..8
 *    LPF   TILT           WIDTH                  LEVEL
 *
 *  jacks: time cv = V/OCT, every other cv jack sums into its knob.
 *  clk_in drives the envelope: attack while high, hold for as long as you hold
 *  the gate, decay when it falls. With NO cable patched it stays a drone — the
 *  jack has to be seen low once and then high before the envelope takes over,
 *  so neither a floating input nor the manual button tap can latch it.
 */

#include "ti_voice.h"
#include "daisysp.h"
#include <new>
#include <math.h>

namespace ti
{
static const int kNumPartials = 16;
static const int kNumVoices   = 3; /* detuned against each other = the beating */

// --- tuning constants — the whole character of the mode lives here ---------
static const float kOctLo       = -3.f; /* deep enough for sub-bass drones */
static const float kOctHi       = 2.f;
static const float kMinFreq     = 4.f; /* below this the fundamental is felt, not heard */
static const float kDetuneMax   = 45.f; /* cents, static spread at DRIFT max */
static const float kDriftMax    = 30.f; /* cents, slow wander at DRIFT max */
static const float kRateLo      = 0.02f; /* Hz */
static const float kRateHi      = 0.5f;
static const float kSymMotion   = 0.35f; /* how hard the drift LFO pushes SYMMETRY */
static const float kFoldMax     = 8.f;  /* wavefolder gain at FOLD max */
static const float kSlopeDark   = 4.0f;  /* TILT: exponent on 1/k */
static const float kSlopeBright = 0.0f;  /* 0 = every partial equal = buzz */
static const float kBrightLift  = 0.9f;  /* bright stacks are peakier but quieter
                                          * in RMS — lift them or TILT feels flat */
static const float kAmpSum      = 0.9f;  /* HarmonicOscillator wants sum < 1 */
static const int   kDsMax       = 48;   /* MANGLE: longest sample-hold */
static const float kBitsMin     = 2.f;  /* MANGLE: fewest bits */
static const float kBitsMax     = 16.f;
static const float kDampLo      = 800.f;   /* DAMP fully up */
static const float kDampHi      = 18000.f; /* DAMP off */
static const float kAtkMin      = 0.001f;  /* seconds */
static const float kAtkMax      = 4.f;
static const float kDecMin      = 0.001f;
static const float kDecMax      = 8.f;
static const float kGlideMax    = 4.f;
static const int   kMaxFirstHarm = 8;
static const float kVoiceGain   = 0.29f; /* keeps the worst case (3 voices in
                                          * phase, bright, lifted) under 1.0 so
                                          * FOLD at zero is genuinely clean */
static const int   kDriftDiv    = 64; /* samples between drift LFO updates */
static const int   kPitchDiv    = 8;  /* samples between pitch/glide updates */

/** Smooth (sine) wavefolder. daisysp's Wavefolder is a TRIANGLE fold: its
 *  turnarounds are hard corners, which spray high harmonics and made the fold
 *  sound like clipping rather than folding, unpredictably so as the drift
 *  moved the level across a fold boundary. sin() turns around smoothly, so the
 *  same amount of folding is far gentler on the top end.
 *
 *  Beyond |x*g| > 1 it folds; below that it's a mild compressive shaping, and
 *  the caller crossfades from dry so FOLD at zero is exactly clean. */
static inline float SineFold(float x, float g)
{
    return sinf(x * g * (PI_F * 0.5f));
}

/** One-pole coefficient that lands near the target in `t` seconds. */
static inline float EnvCoef(float t, float sr)
{
    if(t < 0.0005f)
        return 1.f;
    float c = 3.f / (t * sr); /* tau = t/3, so ~95% of the way in t */
    return c > 1.f ? 1.f : c;
}

class DroneVoice : public Voice
{
  public:
    void Init(float sr) override
    {
        sr_ = sr;
        for(int v = 0; v < kNumVoices; v++)
        {
            osc_[v].Init(sr);
            /* incommensurate starting phases so the three never lock */
            drift_ph_[v]    = 0.17f + 0.41f * (float)v;
            drift_cents_[v] = 0.f;
        }
        dc_l_.Init(sr);
        dc_r_.Init(sr);

        note_target_ = 36.f;
        note_now_    = 36.f;
        f0_          = 65.4f;
        glide_coef_  = 1.f;
        detune_      = 0.f;
        drift_amt_   = 0.f;
        drift_norm_  = 0.f;
        drift_rate_  = kRateLo;
        fold_amt_    = 0.f;
        fold_gain_   = 1.f;
        sym_         = 0.f;
        sym_mod_     = 0.f;
        width_       = 0.6f;
        bright_      = 1.f;
        level_       = 0.8f;
        first_harm_  = 1;

        mangle_on_ = false;
        crush_q_   = 65536.f;
        ds_hold_   = 1;
        ds_cnt_    = 0;
        ds_l_ = ds_r_ = 0.f;

        damp_coef_ = 1.f;
        damp_l_ = damp_r_ = 0.f;

        env_          = 0.f;
        atk_coef_     = EnvCoef(0.01f, sr);
        dec_coef_     = EnvCoef(1.f, sr);
        gate_         = false;
        gate_patched_ = false;
        jack_armed_   = false;

        drift_tick_ = 0;
        pitch_tick_ = 0;

        SetAmps(1.f, kSlopeDark, 1.f);
        UpdateDrift();
        UpdateFreqs();
    }

    void Defaults(int layer, float* out) const override
    {
        if(layer == LAYER_BASE)
        {
            out[K_MIX]  = 0.6f;  /* octave 0 — roundf(-3 + 5v) == 0 for v in .5-.7 */
            out[K_TIME] = 0.45f; /* partials — a warm handful */
            out[K_FBK]  = 0.f;   /* no mangle */
            out[K_VERB] = 0.f;   /* no fold — starts clean */
            out[K_SIZE] = 0.35f; /* a little drift */
            out[K_LPF]  = 0.35f; /* tilt — dark-ish */
        }
        else if(layer == LAYER_SHIFT)
        {
            out[K_MIX]  = 0.5f;  /* fine tune 0 */
            out[K_TIME] = 1.f;   /* even + odd harmonics */
            out[K_FBK]  = 0.5f;  /* mangle character — half crush, half hold */
            out[K_VERB] = 0.5f;  /* symmetry centred */
            out[K_SIZE] = 0.25f; /* drift rate — slow */
            out[K_LPF]  = 0.6f;  /* width */
        }
        else
        {
            out[K_MIX]  = 0.f;                                /* no glide */
            out[K_TIME] = UnmapExp(0.01f, kAtkMin, kAtkMax);  /* 10 ms attack */
            out[K_FBK]  = UnmapExp(1.f, kDecMin, kDecMax);    /* 1 s decay */
            out[K_VERB] = 0.15f;                              /* damp mostly open */
            out[K_SIZE] = 0.f;                                /* stack starts at 1 */
            out[K_LPF]  = 0.8f;                               /* level */
        }
    }

    int VoctChannel() const override { return K_TIME; }

    void SetControls(const Ctl& c) override
    {
        // ---- pitch, with optional glide -----------------------------------
        float oct  = roundf(MapLin(c.p[K_MIX], kOctLo, kOctHi));
        float fine = MapLin(c.alt[K_MIX], -1.f, 1.f);
        note_target_ = c.note + oct * 12.f + fine;
        /* glide is smoothed in pitch, not frequency, so it tracks musically */
        glide_coef_  = EnvCoef(MapLin(c.alt2[K_MIX], 0.f, kGlideMax), sr_)
                       * (float)kPitchDiv;
        if(glide_coef_ > 1.f)
            glide_coef_ = 1.f;

        // ---- the additive stack -------------------------------------------
        float partials = MapLin(c.p[K_TIME], 1.f, (float)kNumPartials);
        float slope    = MapLin(c.p[K_LPF], kSlopeDark, kSlopeBright);
        SetAmps(partials, slope, c.alt[K_TIME]);

        /* where the series starts. Above 1 the fundamental is gone and what's
         * left is a shifted harmonic cluster — hollow, bell-ish. */
        int first = 1 + (int)(Clamp01f(c.alt2[K_SIZE]) * (kMaxFirstHarm - 0.001f));
        if(first != first_harm_)
        {
            first_harm_ = first;
            for(int v = 0; v < kNumVoices; v++)
                osc_[v].SetFirstHarmIdx(first);
        }

        // ---- fold ---------------------------------------------------------
        fold_amt_  = c.p[K_VERB];
        sym_       = MapLin(c.alt[K_VERB], -0.5f, 0.5f);
        fold_gain_ = 1.f + fold_amt_ * (kFoldMax - 1.f);

        // ---- movement -----------------------------------------------------
        drift_norm_ = c.p[K_SIZE];
        detune_     = drift_norm_ * kDetuneMax;
        drift_amt_  = drift_norm_ * kDriftMax;
        drift_rate_ = MapExp(c.alt[K_SIZE], kRateLo, kRateHi);

        // ---- mangle: bitcrush and sample-hold, split by CHARACTER ---------
        float m   = Clamp01f(c.p[K_FBK]);
        float chr = Clamp01f(c.alt[K_FBK]);
        mangle_on_ = m > 0.001f;
        ds_hold_   = 1 + (int)(m * (1.f - chr) * (float)(kDsMax - 1) + 0.5f);
        crush_q_   = powf(2.f, kBitsMax - m * chr * (kBitsMax - kBitsMin));

        // ---- damp, width, level -------------------------------------------
        float fc   = MapExp(c.alt2[K_VERB], kDampHi, kDampLo);
        damp_coef_ = 1.f - expf(-TWOPI_F * fc / sr_);
        if(damp_coef_ > 1.f)
            damp_coef_ = 1.f;
        width_ = c.alt[K_LPF];
        level_ = c.alt2[K_LPF];

        // ---- envelope -----------------------------------------------------
        atk_coef_ = EnvCoef(MapExp(c.alt2[K_TIME], kAtkMin, kAtkMax), sr_);
        dec_coef_ = EnvCoef(MapExp(c.alt2[K_FBK], kDecMin, kDecMax), sr_);

        /* The jack has to read low once before it can be trusted, and only the
         * JACK counts -- not c.gate, which also carries the manual button tap.
         * Latching on the tap is exactly what silenced this mode before. */
        if(!jack_armed_ && !c.gate_jack)
            jack_armed_ = true;
        if(jack_armed_ && c.gate_jack)
            gate_patched_ = true;
        gate_ = c.gate;
    }

    void Process(float& out_l, float& out_r) override
    {
        if(++drift_tick_ >= kDriftDiv)
        {
            drift_tick_ = 0;
            UpdateDrift();
        }
        if(++pitch_tick_ >= kPitchDiv)
        {
            pitch_tick_ = 0;
            UpdateFreqs();
        }

        /* no cable in the gate jack: this stays a drone, full stop */
        float target = gate_patched_ ? (gate_ ? 1.f : 0.f) : 1.f;
        daisysp::fonepole(env_, target, target > env_ ? atk_coef_ : dec_coef_);

        float half = 0.5f * width_;
        float l = 0.f, r = 0.f;
        for(int v = 0; v < kNumVoices; v++)
        {
            float s = osc_[v].Process();
            /* voice 0 left, 1 centre, 2 right; the pans always sum to 1.5 per
             * side, so WIDTH moves the image without moving the level */
            float pan = (v == 0) ? half : (v == 2 ? -half : 0.f);
            l += s * (0.5f + pan);
            r += s * (0.5f - pan);
        }
        float g = kVoiceGain * bright_;
        l *= g;
        r *= g;

        // ---- fold: smooth, and crossfaded from dry so 0 is exactly clean --
        if(fold_amt_ > 0.0001f)
        {
            float ol = (sym_ + sym_mod_) * fold_amt_;
            float orr = (sym_ - sym_mod_) * fold_amt_;
            l += fold_amt_ * (SineFold(l + ol, fold_gain_) - l);
            r += fold_amt_ * (SineFold(r + orr, fold_gain_) - r);
        }

        // ---- mangle -------------------------------------------------------
        if(mangle_on_)
        {
            if(crush_q_ < 30000.f)
            {
                l = roundf(l * crush_q_) / crush_q_;
                r = roundf(r * crush_q_) / crush_q_;
            }
            if(ds_hold_ > 1)
            {
                if(++ds_cnt_ >= ds_hold_)
                {
                    ds_cnt_ = 0;
                    ds_l_   = l;
                    ds_r_   = r;
                }
                l = ds_l_;
                r = ds_r_;
            }
        }

        // ---- damp, DC, level, envelope ------------------------------------
        daisysp::fonepole(damp_l_, l, damp_coef_);
        daisysp::fonepole(damp_r_, r, damp_coef_);
        l = dc_l_.Process(damp_l_);
        r = dc_r_.Process(damp_r_);

        float out = level_ * env_;
        out_l     = tanhf(l * out);
        out_r     = tanhf(r * out);
    }

  private:
    /** Rebuild the partial amplitude table. PARTIALS is a soft limit (the edge
     *  partial fades in over one index, so sweeping it doesn't step), TILT is
     *  the 1/k^slope profile, EVEN/ODD scales the even harmonics away.
     *
     *  Peak-normalising a harmonic stack keeps the peak constant but drops its
     *  RMS as you brighten — which made TILT sound like it was doing very
     *  little. bright_ is a makeup that puts the presence back. */
    void SetAmps(float partials, float slope, float evenodd)
    {
        float sum = 0.f;
        for(int i = 0; i < kNumPartials; i++)
        {
            int   k    = i + 1;
            float edge = partials - (float)i; /* 1 = fully in, 0 = out */
            float w    = edge >= 1.f ? 1.f : (edge <= 0.f ? 0.f : edge);
            float a    = w * powf((float)k, -slope);
            if((k & 1) == 0)
                a *= evenodd;
            amps_[i] = a;
            sum += a;
        }
        float g = kAmpSum / (sum > 1e-6f ? sum : 1e-6f);
        for(int i = 0; i < kNumPartials; i++)
            amps_[i] *= g;
        for(int v = 0; v < kNumVoices; v++)
            osc_[v].SetAmplitudes(amps_);

        bright_ = 1.f + kBrightLift * (1.f - slope / kSlopeDark);
    }

    /** Slow movement: advance the drift LFOs, and let the first of them push
     *  the fold symmetry too — in opposite directions per side, so the timbre
     *  drifts as well as the tuning and the image opens and closes with it. */
    void UpdateDrift()
    {
        static const float kSpread[kNumVoices] = {-1.f, 0.f, 1.f};
        float step = drift_rate_ * (float)kDriftDiv / sr_;

        for(int v = 0; v < kNumVoices; v++)
        {
            /* each voice drifts at its own rate so they never phase-lock */
            drift_ph_[v] += step * (1.f + 0.31f * (float)v);
            if(drift_ph_[v] >= 1.f)
                drift_ph_[v] -= 1.f;

            float lfo = sinf(drift_ph_[v] * TWOPI_F);
            drift_cents_[v] = kSpread[v] * detune_ + lfo * drift_amt_;

            if(v == 0)
                sym_mod_ = lfo * drift_norm_ * kSymMotion;
        }
        /* sym_mod_ is applied in Process, where the fold happens — scaled by
         * FOLD so SYMMETRY can't push a clean signal off centre */
    }

    /** Glide the pitch toward its target and retune the three voices from the
     *  drift offsets. Runs every kPitchDiv samples. */
    void UpdateFreqs()
    {
        daisysp::fonepole(note_now_, note_target_, glide_coef_);
        f0_ = daisysp::mtof(note_now_);
        if(f0_ < kMinFreq)
            f0_ = kMinFreq;

        for(int v = 0; v < kNumVoices; v++)
            osc_[v].SetFreq(f0_
                            * powf(2.f, drift_cents_[v] * (1.f / 1200.f)));
    }

    daisysp::HarmonicOscillator<kNumPartials> osc_[kNumVoices];
    daisysp::DcBlock                          dc_l_, dc_r_;

    float amps_[kNumPartials];
    float drift_ph_[kNumVoices];
    float drift_cents_[kNumVoices];
    float sr_;
    float note_target_, note_now_, f0_, glide_coef_;
    float detune_, drift_amt_, drift_norm_, drift_rate_;
    float fold_amt_, fold_gain_, sym_, sym_mod_;
    float width_, bright_, level_;
    int   first_harm_;

    bool  mangle_on_;
    float crush_q_;
    int   ds_hold_, ds_cnt_;
    float ds_l_, ds_r_;

    float damp_coef_, damp_l_, damp_r_;

    float env_, atk_coef_, dec_coef_;
    bool  gate_, gate_patched_, jack_armed_;

    int   drift_tick_, pitch_tick_;
};

Voice* CreateDroneVoice(void* mem, size_t bytes)
{
    if(bytes < sizeof(DroneVoice))
        return nullptr;
    return new(mem) DroneVoice();
}

} // namespace ti
