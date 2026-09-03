# Project Name
TARGET = SuperSimpleOsc

# ---------------------------------------------------------------------------
# FLASH BUDGET: this build sits at ~98% of the 128 kB internal flash. When the
# next addition overflows it, move the app out to the Daisy bootloader:
#
#   1. once per module:  BOOT_BIN=../../libDaisy/core/dsy_bootloader_v6_2-intdfu-10ms.bin \
#                        make program-boot
#      (use the -10ms blob, not the default -2000ms one, or boot takes 2 s)
#   2. uncomment the line below
#   3. make program-dfu   -- as usual, but now flashing to QSPI
#
# BOOT_SRAM copies the app into SRAM at boot and runs it there: 480 kB of
# space at full speed. BOOT_QSPI would give 7.75 MB but executes in place off
# the QSPI chip, which is slower -- only worth it if we ever bake in samples.
#
# APP_TYPE = BOOT_SRAM
# ---------------------------------------------------------------------------

# rosic (Open303) casts between double* and UINT64* to read float exponents,
# which is a strict-aliasing violation the optimiser is entitled to break.
OPT = -O2 -fno-strict-aliasing

# The Daisy has no heap; hand the FFT static workspaces instead (see the patch
# note in open303/rosic_FourierTransformerRadix2.cpp).
C_DEFS = -DROSIC_STATIC_FFT_WORKSPACE

C_INCLUDES = -Iopen303

# Sources
CPP_SOURCES  = SuperSimpleOsc.cpp mode_drone.cpp mode_acid.cpp mode_perc.cpp

# Open303 DSP (MIT, Robin Schmidt — see open303/LICENSE). fft4g.c is #included
# by rosic_FourierTransformerRadix2.cpp, so it is deliberately not listed here.
CPP_SOURCES += \
open303/GlobalFunctions.cpp \
open303/rosic_AcidPattern.cpp \
open303/rosic_AcidSequencer.cpp \
open303/rosic_AnalogEnvelope.cpp \
open303/rosic_BiquadFilter.cpp \
open303/rosic_BlendOscillator.cpp \
open303/rosic_Complex.cpp \
open303/rosic_DecayEnvelope.cpp \
open303/rosic_EllipticQuarterBandFilter.cpp \
open303/rosic_FourierTransformerRadix2.cpp \
open303/rosic_FunctionTemplates.cpp \
open303/rosic_LeakyIntegrator.cpp \
open303/rosic_MidiNoteEvent.cpp \
open303/rosic_MipMappedWaveTable.cpp \
open303/rosic_NumberManipulations.cpp \
open303/rosic_OnePoleFilter.cpp \
open303/rosic_Open303.cpp \
open303/rosic_RealFunctions.cpp \
open303/rosic_TeeBeeFilter.cpp

# Library Locations
LIBDAISY_DIR = ../../libDaisy/
DAISYSP_DIR = ../../DaisySP/

# Core location, and generic Makefile.
SYSTEM_FILES_DIR = $(LIBDAISY_DIR)/core
include $(SYSTEM_FILES_DIR)/Makefile
