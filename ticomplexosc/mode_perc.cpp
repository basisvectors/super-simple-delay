/** mode_perc.cpp — MODE 3 (STATE led BLINKING): FM percussion voice
 *
 *  One voice meant to cover the whole kit: kicks and toms from the FM pair
 *  with a steep pitch sweep, snares by mixing coloured noise into the body,
 *  rims and clanks from inharmonic ratios at high index, hats from white noise
 *  pushed through the highpass end of TONE with the phaser giving it the
 *  metallic comb.
 *
 *  SIGNAL PATH
 *    pitch env (exponential) -> carrier frequency
 *    modulator sine -> carrier sine       = body, on its own faster envelope
 *    coloured noise (brown/pink/white)    = noise, on the main envelope
 *      -> TONE: a lowpass..bandpass..highpass morph on one knob
 *      -> drive (tanh)
 *      -> stereo phaser (two engines, slightly detuned LFOs)
 *      -> velocity, sampled at the trigger
 *
 *  The body decays faster than the noise (kBodyDecayRatio) so a snare gets a
 *  short thump under a longer rattle from a single DECAY knob.
 *
 *  PANEL — MODE 3
 *  --------------
 *  knobs (base layer)            knobs (hold button A = shift layer)
 *    MIX   DECAY   10ms..2s       MIX   PITCH DECAY  3..300 ms
 *    TIME  FM RATIO 0.5x..12x     TIME  PITCH AMOUNT 0..4 octaves
 *    FBK   FM INDEX 0..12         FBK   DRIVE        clean..dirty
 *    VERB  NOISE   level          VERB  NOISE COLOUR brown..pink..white
 *    SIZE  LEVEL   velocity       SIZE  PHASER       depth
 *    LPF   TONE    lp..bp..hp     LPF   PHASER RATE  0.05..8 Hz
 *
 *  jacks: clk_in = TRIGGER, time cv = V/OCT (base pitch), rsize cv = velocity,
 *  every other cv jack sums into its own knob.
 */

#include "ti_voice.h"
#include "ti_noise.h"
#include "daisysp.h"
#include <new>
#include <math.h>

namespace ti
{
// --- tuning constants — the feel of the voice lives here -------------------
static const float kDecayMin       = 0.01f; /* seconds */
static const float kDecayMax       = 2.f;
static const float kBodyDecayRatio = 0.7f;  /* body is shorter than the noise */
static const float kAttack         = 0.001f;
static const float kRatioMin       = 0.5f;
static const float kRatioMax       = 12.f;
static const float kIndexMax       = 12.f;
static const float kToneMin        = 120.f; /* Hz */
static const float kToneMax        = 14000.f;
static const float kToneRes        = 0.25f;
static const float kPitchDecMin    = 0.003f; /* seconds */
static const float kPitchDecMax    = 0.3f;
static const float kPitchOctMax    = 4.f; /* octaves of sweep */
static const float kDriveMax       = 24.f;
static const float kPhaseRateMin   = 0.05f; /* Hz */
static const float kPhaseRateMax   = 8.f;
static const float kPhaseSpread    = 1.13f; /* R LFO runs slightly faster */
static const float kPhaseDepth     = 0.7f;
static const float kPhaseFeedback  = 0.35f;
static const int   kPhasePoles     = 4;

/* Notch centres, spread over the band. daisysp's own Phaser wrapper parks all
 * of its stages on one frequency (and carries 8 stages whether or not you use
 * them — 77 kB each), so we drive PhaserEngine directly: four stages per side
 * at different centres is both a proper multi-notch sweep and half the RAM. */
static const float kPhaseCentre[kPhasePoles] = {200.f, 420.f, 900.f, 1900.f};

class PercVoice : public Voice
{
  public:
    void Init(float sr) override
    {
        sr_ = sr;

        car_.Init(sr);
        car_.SetWaveform(daisysp::Oscillator::WAVE_SIN);
        mod_.Init(sr);
        mod_.SetWaveform(daisysp::Oscillator::WAVE_SIN);
        noise_.Init();

        tone_.Init(sr);
        tone_.SetRes(kToneRes);

        for(int ch = 0; ch < 2; ch++)
            for(int i = 0; i < kPhasePoles; i++)
            {
                phase_[ch][i].Init(sr);
                phase_[ch][i].SetFreq(kPhaseCentre[i]);
                phase_[ch][i].SetFeedback(kPhaseFeedback);
                phase_[ch][i].SetLfoDepth(kPhaseDepth);
            }

        amp_env_.Init(sr);
        amp_env_.SetTime(daisysp::ADENV_SEG_ATTACK, kAttack);
        amp_env_.SetMax(1.f);
        amp_env_.SetMin(0.f);
        amp_env_.SetCurve(-20.f);

        body_env_.Init(sr);
        body_env_.SetTime(daisysp::ADENV_SEG_ATTACK, kAttack);
        body_env_.SetMax(1.f);
        body_env_.SetMin(0.f);
        body_env_.SetCurve(-20.f);

        base_freq_   = 65.4f;
        ratio_       = 2.f;
        index_       = 3.f;
        noise_amt_   = 0.f;
        noise_col_   = 0.5f;
        tone_morph_  = 0.5f;
        drive_mix_   = 0.f;
        drive_gain_  = 1.f;
        drive_comp_  = 1.f;
        phase_mix_   = 0.f;
        pitch_oct_   = 2.f;
        pitch_v_     = 0.f;
        pitch_coef_  = 0.999f;
        level_       = 0.7f;
        vel_         = 0.7f;
    }

    void Defaults(int layer, float* out) const override
    {
        if(layer == LAYER_BASE)
        {
            out[K_MIX]  = UnmapExp(0.25f, kDecayMin, kDecayMax); /* decay */
            out[K_TIME] = 0.3f;  /* fm ratio */
            out[K_FBK]  = 0.25f; /* fm index */
            out[K_VERB] = 0.f;   /* noise off — starts as a clean kick */
            out[K_SIZE] = 0.8f;  /* level */
            out[K_LPF]  = 0.3f;  /* tone, dark */
        }
        else if(layer == LAYER_SHIFT)
        {
            out[K_MIX]  = UnmapExp(0.04f, kPitchDecMin, kPitchDecMax);
            out[K_TIME] = 0.5f; /* pitch amount — 2 octaves */
            out[K_FBK]  = 0.f;  /* drive off */
            out[K_VERB] = 0.5f; /* pink */
            out[K_SIZE] = 0.f;  /* phaser off */
            out[K_LPF]  = 0.3f; /* phaser rate */
        }
        else
        {
            /* hold-right layer: unassigned in this mode */
            for(int i = 0; i < kNumKnobs; i++)
                out[i] = 0.5f;
        }
    }

    int VoctChannel() const override { return K_TIME; }

    void SetControls(const Ctl& c) override
    {
        base_freq_ = daisysp::mtof(c.note);

        // ---- base layer ---------------------------------------------------
        float decay = MapExp(c.p[K_MIX], kDecayMin, kDecayMax);
        amp_env_.SetTime(daisysp::ADENV_SEG_DECAY, decay);
        body_env_.SetTime(daisysp::ADENV_SEG_DECAY, decay * kBodyDecayRatio);

        ratio_     = MapExp(c.p[K_TIME], kRatioMin, kRatioMax);
        index_     = c.p[K_FBK] * kIndexMax;
        noise_amt_ = c.p[K_VERB];
        level_     = c.p[K_SIZE];

        /* TONE is one knob doing two jobs: it sweeps the cutoff AND morphs the
         * response lowpass -> bandpass -> highpass, so the whole knob is a
         * single dark-to-thin travel with no cancellation in the middle (a
         * plain low/high crossfade would notch out the centre). */
        tone_morph_ = c.p[K_LPF];
        tone_.SetFreq(MapExp(tone_morph_, kToneMin, kToneMax));

        // ---- shift layer --------------------------------------------------
        float pdec  = MapExp(c.alt[K_MIX], kPitchDecMin, kPitchDecMax);
        pitch_coef_ = expf(-1.f / (pdec * sr_));
        pitch_oct_  = c.alt[K_TIME] * kPitchOctMax;

        float d     = c.alt[K_FBK];
        drive_mix_  = d;
        drive_gain_ = 1.f + d * d * kDriveMax;
        drive_comp_ = 0.9f / tanhf(drive_gain_ * 0.4f);

        noise_col_ = c.alt[K_VERB];

        phase_mix_    = c.alt[K_SIZE];
        float ph_rate = MapExp(c.alt[K_LPF], kPhaseRateMin, kPhaseRateMax);
        for(int i = 0; i < kPhasePoles; i++)
        {
            phase_[0][i].SetLfoFreq(ph_rate);
            phase_[1][i].SetLfoFreq(ph_rate * kPhaseSpread);
        }

        // ---- trigger ------------------------------------------------------
        if(c.gate_on)
        {
            /* velocity is sampled at the hit, so CV moving between hits can't
             * warble a tail that's already ringing */
            vel_     = level_;
            pitch_v_ = 1.f;
            amp_env_.Trigger();
            body_env_.Trigger();
        }
    }

    void Process(float& out_l, float& out_r) override
    {
        float a = amp_env_.Process();
        float b = body_env_.Process();

        pitch_v_ *= pitch_coef_;

        // ---- FM body ------------------------------------------------------
        float f = base_freq_ * powf(2.f, pitch_oct_ * pitch_v_);
        mod_.SetFreq(f * ratio_);
        float m  = mod_.Process() * index_ * f * 0.5f;
        float cf = f + m;
        /* deep FM can swing the carrier negative, which walks daisysp's phase
         * accumulator off the end of its wrap logic — clamp at DC */
        car_.SetFreq(cf > 0.f ? cf : 0.f);

        float x = car_.Process() * b * (1.f - noise_amt_)
                  + noise_.Process(noise_col_) * a * noise_amt_;

        // ---- tone: lowpass -> bandpass -> highpass ------------------------
        tone_.Process(x);
        float lo = tone_.Low(), bd = tone_.Band(), hi = tone_.High();
        if(tone_morph_ < 0.5f)
        {
            float t = tone_morph_ * 2.f;
            x       = lo + t * (bd - lo);
        }
        else
        {
            float t = (tone_morph_ - 0.5f) * 2.f;
            x       = bd + t * (hi - bd);
        }

        // ---- drive --------------------------------------------------------
        if(drive_mix_ > 0.001f)
        {
            float wet = tanhf(x * drive_gain_) * drive_comp_;
            x += drive_mix_ * (wet - x);
        }

        // ---- stereo phaser ------------------------------------------------
        float l = x, r = x;
        if(phase_mix_ > 0.001f)
        {
            /* the stages run in parallel and each returns (in + allpass) * 0.5,
             * so normalise by the stage count or it comes back 4x as loud */
            const float pg = 1.f / (float)kPhasePoles;
            float       pl = 0.f, pr = 0.f;
            for(int i = 0; i < kPhasePoles; i++)
            {
                pl += phase_[0][i].Process(x);
                pr += phase_[1][i].Process(x);
            }
            l += phase_mix_ * (pl * pg - l);
            r += phase_mix_ * (pr * pg - r);
        }

        float g = vel_;
        out_l   = l * g;
        out_r   = r * g;
    }

  private:
    daisysp::Oscillator car_, mod_;
    ColourNoise         noise_;
    daisysp::Svf          tone_;
    daisysp::PhaserEngine phase_[2][kPhasePoles];
    daisysp::AdEnv      amp_env_, body_env_;

    float sr_;
    float base_freq_, ratio_, index_;
    float noise_amt_, noise_col_;
    float tone_morph_;
    float drive_mix_, drive_gain_, drive_comp_;
    float phase_mix_;
    float pitch_oct_, pitch_v_, pitch_coef_;
    float level_, vel_;
};

Voice* CreatePercVoice(void* mem, size_t bytes)
{
    if(bytes < sizeof(PercVoice))
        return nullptr;
    return new(mem) PercVoice();
}

} // namespace ti
