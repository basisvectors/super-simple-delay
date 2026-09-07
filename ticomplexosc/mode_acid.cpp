/** mode_acid.cpp — MODE 1 (STATE led OFF): Open303 acid bassline voice
 *
 *  The engine is Robin Schmidt's Open303 (MIT, see open303/LICENSE), vendored
 *  unmodified except for one embedded patch to the FFT (the Daisy has no heap
 *  — see the comment in open303/rosic_FourierTransformerRadix2.cpp). That is
 *  the real TB-303 model: mip-mapped 303 saw/square tables, the TeeBee ladder
 *  with the highpass in its feedback path, the measured env-mod mapping, and
 *  4x oversampling with a 12th-order elliptic decimator.
 *
 *  It is driven here from CV/gate rather than from MIDI, so this file bypasses
 *  Open303::noteOn() (which pushes onto a std::list — no heap) and calls the
 *  protected trigger/slide/release path directly, with float note numbers so
 *  V/OCT is continuous instead of quantised to semitones.
 *
 *  PANEL — MODE 1
 *  --------------
 *  knobs (base layer)          knobs (hold button A = shift layer)
 *    MIX   OCTAVE -2..+2         MIX   DRIVE / distortion
 *    TIME  DECAY  filter env     TIME  SLIDE TIME    0..250 ms  (303 = 60)
 *    FBK   ENV MOD               FBK   AMP DECAY     16..3000 ms (303 = 1230)
 *    VERB  ACCENT amount         VERB  WAVEFORM      saw .. square
 *    SIZE  RESONANCE             SIZE  VOLUME        -24..+12 dB
 *    LPF   CUTOFF (VCF)          LPF   FINE TUNE     -1..+1 semitone
 *
 *  jacks
 *    clk_in       GATE      note on/off
 *    freeze_gate  ACCENT    high at gate-on = accented note
 *    time cv      V/OCT     1V/oct, 0V = C2 (the TIME knob has no CV here)
 *    lpf cv       cutoff        fbk cv   env mod      mix cv  drive
 *    rmix cv      accent amt    rsize cv resonance
 *
 *  SLIDES: one gate jack can't express overlapping notes, so pitch is taken
 *  from V/OCT every block and pushed through the 303's own slew limiter. Turn
 *  SLIDE up and every pitch change glides; at 0 it snaps.
 */

#include "ti_voice.h"

#include <math.h>
#include <new>

/* rosic leaks macros (PI, TINY, INF, ...) — nothing daisy-flavoured may be
 * included after this point in this translation unit. */
#include "rosic_Open303.h"

namespace ti
{
// --- tuning constants — the whole feel of the panel lives here -------------
static const float kCutoffMin  = 200.f;  /* TeeBee clamps below 200 Hz anyway */
static const float kCutoffMax  = 6000.f;
static const float kDecayMin   = 30.f;   /* Devil Fish range; stock 303 = 200..2000 */
static const float kDecayMax   = 3000.f;
static const float kAccentDecayMs = 200.f; /* stock 303, fixed */
static const float kAmpDecMin  = 16.f;
static const float kAmpDecMax  = 3000.f;
static const float kSlideMaxMs = 250.f;
static const float kVolMinDb   = -24.f;
static const float kVolMaxDb   = 12.f;
static const float kDriveMax   = 24.f;   /* peak pre-shaper gain */
static const float kDriveRef   = 0.4f;   /* nominal output peak, for makeup gain */

// ---------------------------------------------------------------------------
// Open303 with a CV/gate front door.
// ---------------------------------------------------------------------------
class Open303CV : public rosic::Open303
{
  public:
    /** Note on. Only the very first note snaps the pitch; after that the slew
     *  limiter handles every pitch change, which is what makes SLIDE work. */
    void TriggerF(double note, bool has_accent)
    {
        bool first = idle;
        if(idle)
        {
            /* only safe to reset state when nothing is sounding */
            oscillator.resetPhase();
            filter.reset();
            highpass1.reset();
            highpass2.reset();
            allpass.reset();
            notch.reset();
            antiAliasFilter.reset();
            ampDeClicker.reset();
        }
        ApplyAccent(has_accent);
        oscFreq = pitchToFreq(note, tuning);
        if(first)
            pitchSlewLimiter.setState(oscFreq);
        mainEnv.trigger();
        ampEnv.noteOn(true, (int)note, 64);
        idle = false;
    }

    /** Pitch target, updated every block; the slew limiter glides to it. */
    void SetPitchF(double note) { oscFreq = pitchToFreq(note, tuning); }

    void ReleaseF() { ampEnv.noteOff(); }

    /** The stock setDecay() only takes effect at the next note-on. This makes
     *  the DECAY knob audible while a note is still ringing. */
    void SetDecayLive(double normal_ms, double accent_ms)
    {
        normalDecay = normal_ms;
        accentDecay = accent_ms;
        setMainEnvDecay(accentGain > 0.0 ? accent_ms : normal_ms);
    }

  private:
    void ApplyAccent(bool has_accent)
    {
        if(has_accent)
        {
            accentGain = accent; /* `accent` is the 0..1 accent amount */
            setMainEnvDecay(accentDecay);
            ampEnv.setRelease(accentAmpRelease);
        }
        else
        {
            accentGain = 0.0;
            setMainEnvDecay(normalDecay);
            ampEnv.setRelease(normalAmpRelease);
        }
    }
};

// ---------------------------------------------------------------------------
class AcidVoice : public Voice
{
  public:
    void Init(float sr) override
    {
        synth_.setSampleRate(sr);
        /* character that isn't on the panel — stock 303 values */
        synth_.setNormalAttack(3.0);
        synth_.setAccentAttack(3.0);
        synth_.setAccentDecay(kAccentDecayMs);
        synth_.setAmpRelease(1.0);
        synth_.setTuning(440.0);
        note_       = 36.f;
        drive_mix_  = 0.f;
        drive_gain_ = 1.f;
        drive_comp_ = 1.f;
    }

    void Defaults(int layer, float* out) const override
    {
        if(layer == LAYER_BASE)
        {
            out[K_MIX]  = 0.5f;                                  /* octave 0 */
            out[K_TIME] = UnmapExp(400.f, kDecayMin, kDecayMax);  /* decay */
            out[K_FBK]  = 0.25f;                                  /* env mod 25% */
            out[K_VERB] = 0.5f;                                   /* accent 50% */
            out[K_SIZE] = 0.5f;                                   /* resonance 50% */
            out[K_LPF]  = UnmapExp(1000.f, kCutoffMin, kCutoffMax);
        }
        else if(layer == LAYER_SHIFT)
        {
            out[K_MIX]  = 0.f;                                    /* drive off */
            out[K_TIME] = 60.f / kSlideMaxMs;                     /* 303 slide */
            out[K_FBK]  = UnmapExp(1230.f, kAmpDecMin, kAmpDecMax);
            out[K_VERB] = 0.f;                                    /* saw */
            out[K_SIZE] = (-12.f - kVolMinDb) / (kVolMaxDb - kVolMinDb);
            out[K_LPF]  = 0.5f;                                   /* fine tune 0 */
        }
        else
        {
            /* hold-right layer: unassigned in this mode */
            for(int i = 0; i < kNumKnobs; i++)
                out[i] = 0.5f;
        }
    }

    /** the TIME knob's CV jack becomes V/OCT in this mode */
    int VoctChannel() const override { return K_TIME; }

    void SetControls(const Ctl& c) override
    {
        // ---- pitch: V/OCT + this mode's own octave / fine tune ------------
        float oct  = roundf(MapLin(c.p[K_MIX], -2.f, 2.f));
        float fine = MapLin(c.alt[K_LPF], -1.f, 1.f);
        note_      = c.note + oct * 12.f + fine;
        if(note_ < 0.f)
            note_ = 0.f;
        else if(note_ > 127.f)
            note_ = 127.f;
        synth_.SetPitchF(note_);

        // ---- base layer ---------------------------------------------------
        synth_.setCutoff(MapExp(c.p[K_LPF], kCutoffMin, kCutoffMax));
        synth_.setResonance(c.p[K_SIZE] * 100.0);
        synth_.setEnvMod(c.p[K_FBK] * 100.0);
        synth_.SetDecayLive(MapExp(c.p[K_TIME], kDecayMin, kDecayMax),
                            kAccentDecayMs);
        synth_.setAccent(c.p[K_VERB] * 100.0);

        // ---- shift layer --------------------------------------------------
        synth_.setVolume(MapLin(c.alt[K_SIZE], kVolMinDb, kVolMaxDb));
        synth_.setSlideTime(MapLin(c.alt[K_TIME], 0.f, kSlideMaxMs));
        synth_.setAmpDecay(MapExp(c.alt[K_FBK], kAmpDecMin, kAmpDecMax));
        synth_.setWaveform(c.alt[K_VERB]);

        // ---- overdrive (post filter — the TB_303 filter mode ignores its
        //      own drive parameter, so the distortion lives out here) -------
        float d     = c.alt[K_MIX];
        drive_mix_  = d;
        drive_gain_ = 1.f + d * d * kDriveMax;
        drive_comp_ = 0.9f / tanhf(drive_gain_ * kDriveRef);

        // ---- gate ---------------------------------------------------------
        if(c.gate_on)
            synth_.TriggerF(note_, c.accent);
        if(c.gate_off)
            synth_.ReleaseF();
    }

    void Process(float& out_l, float& out_r) override
    {
        float x = (float)synth_.getSample();
        if(drive_mix_ > 0.001f)
        {
            float wet = tanhf(x * drive_gain_) * drive_comp_;
            x += drive_mix_ * (wet - x);
        }
        out_l = x;
        out_r = x;
    }

    void Release() override { synth_.ReleaseF(); }

  private:
    Open303CV synth_;
    float     note_;
    float     drive_mix_, drive_gain_, drive_comp_;
};

Voice* CreateAcidVoice(void* mem, size_t bytes)
{
    if(bytes < sizeof(AcidVoice))
        return nullptr;
    return new(mem) AcidVoice();
}

} // namespace ti
