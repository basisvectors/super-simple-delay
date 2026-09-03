#include "rosic_FourierTransformerRadix2.h"
#include "fft4g.c"
using namespace rosic;

#ifdef ROSIC_STATIC_FFT_WORKSPACE
//-------------------------------------------------------------------------------------------------
// EMBEDDED PATCH (tissd/ticomplexosc) -- the Daisy has no usable heap: libDaisy's linker script
// leaves the .heap section empty, so new/delete would fail at runtime. The FFT is only ever used
// to render the mip-mapped wavetables at init, always at N = tableLength = 2048, and there is
// exactly one transformer per MipMappedWaveTable (Open303 has two). So instead of allocating we
// hand each transformer a fixed workspace out of a small static pool in SDRAM.
//
// One workspace PER transformer, not shared: setDirection() conjugates the twiddle table w[] in
// place, so two transformers with different `direction` state cannot share it.
//
// The pool lives in .sdram_bss, which is NOLOAD (garbage at boot) -- that is fine: ip[0] is set to
// 0 below to force Ooura's re-initialisation, w[] is then filled by makewt/makect, and tmpBuffer
// is always written before it is read. The slot counter is a normal global so it IS zeroed.
namespace
{
  static const int kFftMaxN       = 2048;
  static const int kFftNumSlots   = 4; // Open303 needs 2; spare room for future voices

  struct FftWorkspace
  {
    double w[2 * kFftMaxN];
    double tmp[2 * kFftMaxN]; // reinterpreted as Complex[kFftMaxN] (Complex == {re, im})
    int    ip[4 + 64];        // Ooura needs ceil(4 + sqrt(N)) ints; 4 + 46 for N = 2048
  };

  __attribute__((section(".sdram_bss"))) FftWorkspace gFftPool[kFftNumSlots];
  int gFftSlotsUsed = 0;
}
#endif

//-------------------------------------------------------------------------------------------------
// construction/destruction:

FourierTransformerRadix2::FourierTransformerRadix2()
{
  N                   = 0;
  logN                = 0;
  direction           = FORWARD;
  normalizationMode   = NORMALIZE_ON_INVERSE_TRAFO;
  normalizationFactor = 1.0;
  w                   = NULL;
  ip                  = NULL;
  tmpBuffer           = NULL;

#ifdef ROSIC_STATIC_FFT_WORKSPACE
  // claim a workspace slot for the lifetime of this object (never released -- these objects are
  // constructed once, at init, and live forever). If the pool were ever exhausted we fall back to
  // slot 0 rather than dereferencing null; bump kFftNumSlots if that ever fires.
  int slot   = gFftSlotsUsed < kFftNumSlots ? gFftSlotsUsed++ : 0;
  w          = gFftPool[slot].w;
  ip         = gFftPool[slot].ip;
  tmpBuffer  = reinterpret_cast<Complex*>(gFftPool[slot].tmp);
#endif

  setBlockSize(256);
}

FourierTransformerRadix2::~FourierTransformerRadix2()
{
#ifndef ROSIC_STATIC_FFT_WORKSPACE
  // free dynamically allocated memory:
  if( w != NULL )
    delete[] w;
  if( ip != NULL )
    delete[] ip;
  if( tmpBuffer != NULL )
    delete[] tmpBuffer;
#endif
}

//-------------------------------------------------------------------------------------------------
// parameter settings:

void FourierTransformerRadix2::setBlockSize(int newBlockSize)
{
  // check new blocksize for validity:
  if( newBlockSize >= 2 && isPowerOfTwo(newBlockSize) )
  {
    // check, if the new blocksize is actually different from the old one in order to avoid 
    // unnecesarry re-allocations and re-computations:
    if( newBlockSize != N )
    {
      N    = newBlockSize;
      logN = (int) floor( log2((double) N + 0.5 ) );
      updateNormalizationFactor();

#ifdef ROSIC_STATIC_FFT_WORKSPACE
      // buffers are pre-assigned from the static pool and sized for kFftMaxN -- nothing to
      // (re-)allocate, we only have to tell Ooura's routines to re-initialise for the new N.
      rassert( N <= kFftMaxN );
      ip[0] = 0;
#else
      if( w != NULL )
        delete[] w;
      w    = new double[2*N];

      if( ip != NULL )
        delete[] ip;
      ip    = new int[(int) ceil(4.0+sqrt((double)N))];
      ip[0] = 0; // indicate that re-initialization is necesarry

      if( tmpBuffer != NULL )
        delete[] tmpBuffer;
      tmpBuffer = new Complex[N];
#endif
    }
  }
  else if( !isPowerOfTwo(newBlockSize) || newBlockSize <= 1 )
    DEBUG_BREAK; // this class can only deal with blocksizes >= 2 that are a power of two
}

void FourierTransformerRadix2::setDirection(int newDirection)
{
  if( newDirection >= FORWARD && newDirection <= INVERSE )
  {
    // only when the new direction is actually different form the old one, we have to conjugate 
    // all the twiddle-factors, otherwise everything must stay as is:
    if( newDirection != direction )
    {
      direction = newDirection;
      updateNormalizationFactor();
    }
  }
  else
    DEBUG_BREAK; // passed int-parameter does not correspond to any meaningful enum-field
}

void FourierTransformerRadix2::setNormalizationMode(int newNormalizationMode)
{
  if( newNormalizationMode >= NORMALIZE_ON_FORWARD_TRAFO && 
      newNormalizationMode <= ORTHONORMAL_TRAFO )
  {
    normalizationMode = newNormalizationMode;
    updateNormalizationFactor();
  }
  else
    DEBUG_BREAK; // passed int-parameter does not correspond to any meaningful enum-field
}

void FourierTransformerRadix2::setRealSignalMode(bool willBeUsedForRealSignals)
{
  ip[0] = 0; // retriggers twiddle-factor computation
}

//-------------------------------------------------------------------------------------------------
// signal processing:

void FourierTransformerRadix2::transformComplexBufferInPlace(Complex *buffer)
{
  // retrieve the adresses of the real part of the first array entries in order to treat the 
  // Complex arrays as arrays of two successive double-numbers:
  double* d_buffer = &(buffer[0].re);

  // normalize the FFT-input, if required:
  if( normalizationFactor != 1.0 )
  {
    for(int n=0; n<2*N; n++)
      d_buffer[n] *= normalizationFactor;
  }

  // use Ooura's routine:
  int sign;
  if( direction == FORWARD )
    sign = -1;
  else
    sign = +1;
  cdft(2*N, sign, d_buffer, ip, w);
}

void FourierTransformerRadix2::transformComplexBuffer(Complex *inBuffer, Complex *outBuffer)
{
  // retrieve the adresses of the real part of the first array entries in order to treat the 
  // Complex arrays as arrays of two successive double-numbers:
  double* d_inBuffer  = &(inBuffer[0].re);
  double* d_outBuffer = &(outBuffer[0].re);

  // copy the input into the output for the in-place routine (thereby normalize, if necesarry):
  int n;
  if( normalizationFactor != 1.0 )
  {
    for(n=0; n<2*N; n++)
      d_outBuffer[n] = d_inBuffer[n] * normalizationFactor;
  }
  else
  {
    for(n=0; n<2*N; n++)
      d_outBuffer[n] = d_inBuffer[n];
  }

  // use Ooura's routine:
  int sign;
  if( direction == FORWARD )
    sign = -1;
  else
    sign = +1;
  cdft(2*N, sign, d_outBuffer, ip, w);
}

//-------------------------------------------------------------------------------------------------
// convenience functions for real signal:

void FourierTransformerRadix2::transformRealSignal(double *inSignal, Complex *outSpectrum)
{
  setDirection(FORWARD);

  // retrieve the adress of the real part of the first array entry of the output array in order to
  // treat the Complex array as array of two successive double-numbers:
  double* d_outBuffer = &(outSpectrum[0].re);

  // copy the input into the output for the in-place routine (thereby normalize, if necesarry):
  int n;
  if( normalizationFactor != 1.0 )
  {
    for(n=0; n<N; n++)
      d_outBuffer[n] = inSignal[n] * normalizationFactor;
  }
  else
  {
    for(n=0; n<N; n++)
      d_outBuffer[n] = inSignal[n];
  }

  // use Ooura's routine:
  rdft(N, 1, d_outBuffer, ip, w);

  // for some reason, this routine returns the second half of the spectrum (the complex conjugate 
  // values of the desired first half), so we need to take the complex conjugates:
  for(n=3; n<N; n+=2) // start at n=3 (imaginary part of the first bin after DC)
    d_outBuffer[n] = -d_outBuffer[n];
}

void FourierTransformerRadix2::transformRealSignal(double *signal, double *reAndIm)
{
  Complex* c_reAndIm = (Complex*) &(reAndIm[0]);
  transformRealSignal(signal, c_reAndIm);
}


void FourierTransformerRadix2::getRealSignalMagnitudesAndPhases(double *signal, 
                                                                double *magnitudes, double *phases)
{
  transformRealSignal(signal, tmpBuffer);

  // store the two purely real transform values at DC and Nyquist-frequency in the first fields of 
  // the magnitude- and phase- arrays respectively:
  magnitudes[0] = tmpBuffer[0].re;
  phases[0]     = tmpBuffer[0].im;

  // fill the rest of the array with the magnitudes and phases of the regular bins:
  double* dBuffer = &(tmpBuffer[0].re);
  double  re, im;
  int     k;
  for(k=1; k<N/2; k++)
  {
    re            = dBuffer[2*k];
    im            = dBuffer[2*k+1];
    magnitudes[k] = sqrt(re*re + im*im);
    if( re == 0.0 && im == 0.0 )
      phases[k] = 0.0;
    else
      phases[k] = atan2(im, re);
  }
}

void FourierTransformerRadix2::getRealSignalMagnitudes(double *signal, double *magnitudes)
{
  transformRealSignal(signal, tmpBuffer);
  magnitudes[0] = tmpBuffer[0].re;

  double* dBuffer = &(tmpBuffer[0].re);
  double  re, im;
  int     k;
  for(k=1; k<N/2; k++)
  {
    re            = dBuffer[2*k];
    im            = dBuffer[2*k+1];
    magnitudes[k] = sqrt(re*re + im*im);
  }
}

void FourierTransformerRadix2::transformSymmetricSpectrum(Complex *inSpectrum, double *outSignal)
{
  setDirection(INVERSE);

  // retrieve the adress of the real part of the first array entry of the output array in order to
  // treat the Complex array as array of two successive double-numbers:
  double* d_inBuffer = &(inSpectrum[0].re);

  // copy the input into the output for the in-place routine (thereby normalize, if necesarry):
  int n;
  if( normalizationFactor != 1.0 )
  {
    for(n=0; n<N; n++)
      outSignal[n] = 2.0 * d_inBuffer[n] * normalizationFactor;
  }
  else
  {
    for(n=0; n<N; n++)
      outSignal[n] = 2.0 * d_inBuffer[n];
  }

  // for some reason, the subsequent routine expects the second half of the spectrum (the complex 
  // conjugate values of the first half), so we need to take the complex conjugates:
  for(n=3; n<N; n+=2) // start at n=3 (imaginary part of the first bin after DC)
    outSignal[n] = -outSignal[n];

  // use Ooura's routine:
  rdft(N, -1, outSignal, ip, w);
}

void FourierTransformerRadix2::transformSymmetricSpectrum(double *reAndIm, double *signal)
{
  Complex* c_reAndIm = (Complex*) &(reAndIm[0]);
  transformSymmetricSpectrum(c_reAndIm, signal);
}

void FourierTransformerRadix2::getRealSignalFromMagnitudesAndPhases(double *magnitudes, 
                                                                    double *phases, 
                                                                    double *signal)
{
  tmpBuffer[0].re = magnitudes[0];
  tmpBuffer[0].im = phases[0];

  int k;
  double* dBuffer = &(tmpBuffer[0].re);
  double  s, c;
  for(k=1; k<N/2; k++)
  {
    sinCos(phases[k], &s, &c);
    dBuffer[2*k]   = magnitudes[k] * c;
    dBuffer[2*k+1] = magnitudes[k] * s;
  }

  transformSymmetricSpectrum(tmpBuffer, signal);
}

//-------------------------------------------------------------------------------------------------
// pre-calculations:

void FourierTransformerRadix2::updateNormalizationFactor()
{
  if( (normalizationMode == NORMALIZE_ON_FORWARD_TRAFO && direction == FORWARD) ||
      (normalizationMode == NORMALIZE_ON_INVERSE_TRAFO && direction == INVERSE)    )
  {
    normalizationFactor = 1.0 / (double) N;
  }
  else if( normalizationMode == ORTHONORMAL_TRAFO )
  {
    normalizationFactor = 1.0 / sqrt((double) N);
  }
  else
    normalizationFactor = 1.0;
}



