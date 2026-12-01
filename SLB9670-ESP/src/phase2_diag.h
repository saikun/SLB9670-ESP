// Phase 2 bring-up tests and wiring diagnostics (all of them reset the TPM).
#pragma once

#include "tpm_tis_spi.h"

namespace phase2 {

// Single, fully traced DID_VID read. Returns true when VID/DID match.
bool tracedDidVidRead(tpm::TisSpi& spi);

// Reset + traced read + info registers + 200 reads each at 1 MHz and 4 MHz.
void run(tpm::TisSpi& spi);

// MISO internal pull-up / pull-down test: is the TPM driving MISO at all?
void runMisoPullTest(tpm::TisSpi& spi);

// Drives CS# / SCLK / MOSI / RST# high one at a time for a multimeter check.
void runWiringTest(tpm::TisSpi& spi);

}  // namespace phase2
