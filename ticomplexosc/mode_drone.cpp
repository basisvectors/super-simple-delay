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
 *    coloured noise -> frequency of the stack        (NOISE = noise FM depth)
 *    3 x HarmonicOscillator<16>, slowly detuned against each other
 *      -> panned by WIDTH, summed
 *      -> triangle wavefolder (gain = FOLD, offset = SYMMETRY, which the
 *         drift LFO also pushes around, in opposite directions per side)
 *      -> DC block
 *      + a little of the same noise, direct, for air
 *
 *  NOISE IS NOT A LAYER, IT'S A MODULATOR. Adding hiss on top of a drone just
 *  makes it hissy; pushing noise into the oscillator's frequency makes the
 *  tone itself unstable and grainy, and it's the more interesting of the two
 *  by a distance. NOISE COLOUR then stops being a tone control and becomes a
 *  character control: brown is a slow drunken wobble, pink burbles, white is
 *  fizz and grain. Only a small, curved amount of the noise is heard directly.
 *
 *  The partial stack is shaped by three controls that between them cover most
 *  static waveforms: TILT is the spectral slope (slope 1 ~ saw, 2 ~ triangle),
 *  PARTIALS is a soft limit on how far up the series goes, and EVEN/ODD mutes
 *  the even harmonics for the hollow square/clarinet end.
 *
 *  PANEL — MODE 1
 *  --------------
 *  knobs (base layer)            knobs (hold button A = shift layer)
 *    MIX   OCTAVE  -3..+2         MIX   FINE TUNE   +-1 semitone
 *    TIME  PARTIALS 1..16         TIME  EVEN/ODD    all .. odd only
 *    FBK   NOISE   fm depth       FBK   NOISE COLOUR brown..pink..white
 *    VERB  FOLD    timbre         VERB  SYMMETRY    fold offset
 *    SIZE  DRIFT   detune+motion  SIZE  DRIFT RATE  0.02 .. 0.5 Hz
 *    LPF   TILT    dark..bright   LPF   WIDTH       mono .. wide
 *
 *  jacks: time cv = V/OCT, every other cv jack sums into its knob. clk_in is
 *  ignored here.
 */

#include "ti_voice.h"
#include "ti_noise.h"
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
static const float kFoldMax     = 12.f;  /* wavefolder gain at FOLD max */
static const float kSlopeDark   = 4.0f;  /* TILT: exponent on 1/k */
static const float kSlopeBright = 0.0f;  /* 0 = every partial equal = buzz */
static const float kBrightLift  = 0.9f;  /* bright stacks are peakier but quieter
                                          * in RMS — lift them or TILT feels flat */
static const float kAmpSum      = 0.9f;  /* HarmonicOscillator wants sum < 1 */
static const float kFmCentsMax  = 900.f; /* noise FM depth at NOISE max */
static const float kFmCurve     = 2.5f;  /* knob taper — gentle at the bottom */
static const float kNoiseBleed  = 0.16f; /* how much noise is heard directly */
static const float kVoiceGain   = 0.29f; /* keeps the worst case (3 voices in
                                          * phase, bright, lifted) under 1.0 so
                                          * FOLD at zero is genuinely clean */
static const float kOutLevel    = 0.8f;
static const int   kDriftDiv    = 64; /* samples between drift LFO updates */
static const int   kFmDiv       = 8;  /* samples between noise FM updates */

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
        fold_l_.Init();
        fold_r_.Init();
        dc_l_.Init(sr);
        dc_r_.Init(sr);
        noise_l_.Init();
        noise_r_.Init();

        f0_          = 65.4f;
        detune_      = 0.f;
        drift_amt_   = 0.f;
        drift_norm_  = 0.f;
        drift_rate_  = kRateLo;
        fm_cents_    = 0.f;
        fm_depth_    = 0.f;
        noise_col_   = 0.5f;
        noise_bleed_ = 0.f;
        width_       = 0.6f;
        fold_amt_    = 0.f;
        sym_         = 0.f;
        sym_mod_     = 0.f;
        bright_      = 1.f;
        drift_tick_  = 0;
        fm_tick_     = 0;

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
            out[K_FBK]  = 0.f;   /* no noise FM */
            out[K_VERB] = 0.f;   /* no fold — starts clean */
            out[K_SIZE] = 0.35f; /* a little drift */
            out[K_LPF]  = 0.35f; /* tilt — dark-ish */
        }
        else
        {
            out[K_MIX]  = 0.5f;  /* fine tune 0 */
            out[K_TIME] = 1.f;   /* even + odd harmonics */
            out[K_FBK]  = 0.5f;  /* pink */
            out[K_VERB] = 0.5f;  /* symmetry centred */
            out[K_SIZE] = 0.25f; /* drift rate — slow */
            out[K_LPF]  = 0.6f;  /* width */
        }
    }

    int VoctChannel() const override { return K_TIME; }

    void SetControls(const Ctl& c) override
    {
        // ---- pitch --------------------------------------------------------
        float oct  = roundf(MapLin(c.p[K_MIX], kOctLo, kOctHi));
        float fine = MapLin(c.alt[K_MIX], -1.f, 1.f);
        float note = c.note + oct * 12.f + fine;
        f0_        = daisysp::mtof(note);
        if(f0_ < kMinFreq)
            f0_ = kMinFreq;

        // ---- the additive stack -------------------------------------------
        float partials = MapLin(c.p[K_TIME], 1.f, (float)kNumPartials);
        float slope    = MapLin(c.p[K_LPF], kSlopeDark, kSlopeBright);
        SetAmps(partials, slope, c.alt[K_TIME]);

        // ---- fold ---------------------------------------------------------
        fold_amt_ = c.p[K_VERB];
        sym_      = MapLin(c.alt[K_VERB], -0.5f, 0.5f);
        float gain = 1.f + fold_amt_ * (kFoldMax - 1.f);
        fold_l_.SetGain(gain);
        fold_r_.SetGain(gain);

        // ---- movement -----------------------------------------------------
        drift_norm_ = c.p[K_SIZE];
        detune_     = drift_norm_ * kDetuneMax;
        drift_amt_  = drift_norm_ * kDriftMax;
        drift_rate_ = MapExp(c.alt[K_SIZE], kRateLo, kRateHi);

        // ---- noise: depth is curved so the bottom of the knob is gentle ---
        float n      = powf(Clamp01f(c.p[K_FBK]), kFmCurve);
        fm_depth_    = n * kFmCentsMax;
        noise_bleed_ = n * kNoiseBleed;
        noise_col_   = c.alt[K_FBK];

        width_ = c.alt[K_LPF];
    }

    void Process(float& out_l, float& out_r) override
    {
        if(++drift_tick_ >= kDriftDiv)
        {
            drift_tick_ = 0;
            UpdateDrift();
        }

        /* noise runs every sample: the direct bleed needs it, and the FM
         * modulator is taken from the same source a few times per period */
        float nl = noise_l_.Process(noise_col_);
        float nr = noise_r_.Process(noise_col_);

        if(++fm_tick_ >= kFmDiv)
        {
            fm_tick_  = 0;
            fm_cents_ = nl * fm_depth_;
            UpdateFreqs();
        }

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

        l = dc_l_.Process(fold_l_.Process(l)) * kOutLevel;
        r = dc_r_.Process(fold_r_.Process(r)) * kOutLevel;

        if(noise_bleed_ > 0.0001f)
        {
            /* fold the two noise sources together as WIDTH closes */
            float nm = 0.5f * (nl + nr);
            l += (nm + width_ * (nl - nm)) * noise_bleed_;
            r += (nm + width_ * (nr - nm)) * noise_bleed_;
        }

        out_l = tanhf(l);
        out_r = tanhf(r);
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

        /* offset only bites once we're actually folding, so SYMMETRY can't
         * shove a clean signal off-centre */
        fold_l_.SetOffset((sym_ + sym_mod_) * fold_amt_);
        fold_r_.SetOffset((sym_ - sym_mod_) * fold_amt_);
    }

    /** Retune the three voices from the drift offsets plus the current noise
     *  FM sample. Runs every kFmDiv samples — fast enough for the noise to
     *  read as grain rather than as a wobble. */
    void UpdateFreqs()
    {
        for(int v = 0; v < kNumVoices; v++)
        {
            float cents = drift_cents_[v] + fm_cents_;
            osc_[v].SetFreq(f0_ * powf(2.f, cents * (1.f / 1200.f)));
        }
    }

    daisysp::HarmonicOscillator<kNumPartials> osc_[kNumVoices];
    daisysp::Wavefolder                       fold_l_, fold_r_;
    daisysp::DcBlock                          dc_l_, dc_r_;
    ColourNoise                               noise_l_, noise_r_;

    float amps_[kNumPartials];
    float drift_ph_[kNumVoices];
    float drift_cents_[kNumVoices];
    float sr_;
    float f0_;
    float detune_, drift_amt_, drift_norm_, drift_rate_;
    float fm_cents_, fm_depth_;
    float noise_col_, noise_bleed_;
    float width_;
    float fold_amt_, sym_, sym_mod_;
    float bright_;
    int   drift_tick_, fm_tick_;
};

Voice* CreateDroneVoice(void* mem, size_t bytes)
{
    if(bytes < sizeof(DroneVoice))
        return nullptr;
    return new(mem) DroneVoice();
}

} // namespace ti
