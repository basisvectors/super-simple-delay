/** mode_drone.cpp — MODE 1 (STATE led OFF): additive drone voice
 *
 *  West-coast in shape: instead of taking harmonics away with a filter, this
 *  starts at a pure sine and ADDS them — an additive partial stack, then a
 *  Buchla-style wavefolder with a symmetry offset for the harmonics additive
 *  synthesis can't reach. There is no lowpass anywhere in the signal path.
 *
 *  Built to sit under an ambient bed: it drones on its own with nothing but a
 *  V/OCT cable, goes down three octaves for sub-bass work, and everything
 *  moves slowly.
 *
 *  SIGNAL PATH
 *    3 x HarmonicOscillator<16>, slowly detuned against each other
 *      -> panned by WIDTH, summed
 *      -> triangle wavefolder (gain = FOLD, offset = SYMMETRY)
 *      -> DC block
 *      + noise (brown -> pink -> white), added clean, post-fold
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
 *    FBK   NOISE   level          FBK   NOISE COLOUR brown..pink..white
 *    VERB  FOLD    timbre         VERB  SYMMETRY    fold offset
 *    SIZE  DRIFT   detune+motion  SIZE  DRIFT RATE  0.02 .. 0.5 Hz
 *    LPF   TILT    dark..bright   LPF   WIDTH       mono .. wide
 *
 *  jacks: time cv = V/OCT, clk_in = optional gate (drones until one is
 *  patched, then fades in/out slowly), every other cv jack sums into its knob.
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

// --- tuning constants ------------------------------------------------------
static const float kOctLo      = -3.f; /* deep enough for sub-bass drones */
static const float kOctHi      = 2.f;
static const float kMinFreq    = 4.f;   /* below this the fundamental is felt, not heard */
static const float kDetuneMax  = 16.f;  /* cents, static spread at DRIFT max */
static const float kDriftMax   = 9.f;   /* cents, slow wander at DRIFT max */
static const float kRateLo     = 0.02f; /* Hz */
static const float kRateHi     = 0.5f;
static const float kFoldMax    = 4.f;   /* wavefolder gain at FOLD max */
static const float kSlopeDark  = 3.0f;  /* TILT: exponent on 1/k */
static const float kSlopeBright = 0.25f;
static const float kAmpSum     = 0.9f;  /* HarmonicOscillator wants sum < 1 */
static const float kOscLevel   = 0.5f;
static const float kNoiseLevel = 0.45f;
static const int   kDriftDiv   = 64; /* samples between drift updates */

// ---------------------------------------------------------------------------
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
            drift_ph_[v] = 0.17f + 0.41f * (float)v;
        }
        fold_l_.Init();
        fold_r_.Init();
        dc_l_.Init(sr);
        dc_r_.Init(sr);
        noise_l_.Init();
        noise_r_.Init();

        f0_         = 65.4f;
        detune_     = 0.f;
        drift_amt_  = 0.f;
        drift_rate_ = kRateLo;
        noise_amt_  = 0.f;
        noise_col_  = 0.5f;
        width_      = 0.6f;
        env_        = 0.f;
        gate_       = false;
        gate_seen_  = false;
        tick_       = 0;

        SetAmps(0.6f, 1.f, 1.f);
        UpdateFreqs();
    }

    void Defaults(int layer, float* out) const override
    {
        if(layer == LAYER_BASE)
        {
            out[K_MIX]  = 0.6f;  /* octave 0 — roundf(-3 + 5v) == 0 for v in .5-.7 */
            out[K_TIME] = 0.45f; /* partials — a warm handful */
            out[K_FBK]  = 0.f;   /* noise off */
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
        float evenodd  = c.alt[K_TIME];
        SetAmps(partials, slope, evenodd);

        // ---- fold ---------------------------------------------------------
        float fold = c.p[K_VERB];
        float sym  = MapLin(c.alt[K_VERB], -0.5f, 0.5f);
        float gain = 1.f + fold * (kFoldMax - 1.f);
        fold_l_.SetGain(gain);
        fold_r_.SetGain(gain);
        /* offset only bites once we're actually folding, so SYMMETRY can't
         * shove a clean signal off-centre */
        fold_l_.SetOffset(sym * fold);
        fold_r_.SetOffset(sym * fold);

        // ---- movement -----------------------------------------------------
        float drift = c.p[K_SIZE];
        detune_     = drift * kDetuneMax;
        drift_amt_  = drift * kDriftMax;
        drift_rate_ = MapExp(c.alt[K_SIZE], kRateLo, kRateHi);

        // ---- noise / width ------------------------------------------------
        noise_amt_ = c.p[K_FBK];
        noise_col_ = c.alt[K_FBK];
        width_     = c.alt[K_LPF];

        if(c.gate_on)
            gate_seen_ = true;
        gate_ = c.gate;

        UpdateFreqs();
    }

    void Process(float& out_l, float& out_r) override
    {
        if(++tick_ >= kDriftDiv)
        {
            tick_ = 0;
            UpdateFreqs();
        }

        /* drones until a gate is patched; after that it follows it, slowly —
         * ~300 ms in, ~800 ms out */
        float target = (gate_seen_ && !gate_) ? 0.f : 1.f;
        daisysp::fonepole(env_, target, target > env_ ? 0.00007f : 0.000026f);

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
        l *= kOscLevel / 1.5f;
        r *= kOscLevel / 1.5f;

        l = dc_l_.Process(fold_l_.Process(l));
        r = dc_r_.Process(fold_r_.Process(r));

        if(noise_amt_ > 0.001f)
        {
            float nl = noise_l_.Process(noise_col_);
            float nr = noise_r_.Process(noise_col_);
            /* fold the two sources together as WIDTH closes, so mono is mono */
            float nm = 0.5f * (nl + nr);
            nl       = nm + width_ * (nl - nm);
            nr       = nm + width_ * (nr - nm);
            float ng = noise_amt_ * kNoiseLevel;
            l += nl * ng;
            r += nr * ng;
        }

        out_l = tanhf(l * env_);
        out_r = tanhf(r * env_);
    }

  private:
    /** Rebuild the partial amplitude table. PARTIALS is a soft limit (the edge
     *  partial fades in over one index, so sweeping it doesn't step), TILT is
     *  the 1/k^slope profile, EVEN/ODD scales the even harmonics away. */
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
    }

    /** Advance the slow drift LFOs and retune the three voices. Called every
     *  kDriftDiv samples — the LFOs run well under 1 Hz, so that's plenty. */
    void UpdateFreqs()
    {
        static const float kSpread[kNumVoices] = {-1.f, 0.f, 1.f};
        float step = drift_rate_ * (float)kDriftDiv / sr_;

        for(int v = 0; v < kNumVoices; v++)
        {
            /* each voice drifts at its own rate so they never phase-lock */
            drift_ph_[v] += step * (1.f + 0.31f * (float)v);
            if(drift_ph_[v] >= 1.f)
                drift_ph_[v] -= 1.f;

            float lfo   = sinf(drift_ph_[v] * TWOPI_F);
            float cents = kSpread[v] * detune_ + lfo * drift_amt_;
            osc_[v].SetFreq(f0_ * powf(2.f, cents * (1.f / 1200.f)));
        }
    }

    daisysp::HarmonicOscillator<kNumPartials> osc_[kNumVoices];
    daisysp::Wavefolder                       fold_l_, fold_r_;
    daisysp::DcBlock                          dc_l_, dc_r_;
    ColourNoise                               noise_l_, noise_r_;

    float amps_[kNumPartials];
    float drift_ph_[kNumVoices];
    float sr_;
    float f0_;
    float detune_, drift_amt_, drift_rate_;
    float noise_amt_, noise_col_;
    float width_;
    float env_;
    int   tick_;
    bool  gate_, gate_seen_;
};

Voice* CreateDroneVoice(void* mem, size_t bytes)
{
    if(bytes < sizeof(DroneVoice))
        return nullptr;
    return new(mem) DroneVoice();
}

} // namespace ti
