/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast isa_probe.cpp - which instruction sets this build was compiled for.
 *
 * Compiled WITH the target ISA flags (the compiler's predefined macros are the answer); the function only returns a
 * constant, so calling it is safe on any CPU. cpucheck.cpp compares the mask with what the running CPU supports.
 */
#include "isa_probe.h"

extern "C" unsigned crx_isa_built(void)
{
    unsigned m = 0;
#if defined(__AVX__)
    m |= CRX_ISA_AVX;
#endif
#if defined(__AVX2__)
    m |= CRX_ISA_AVX2;
#endif
#if defined(__FMA__) || (defined(_MSC_VER) && defined(__AVX2__))
    m |= CRX_ISA_FMA; /* MSVC /arch:AVX2 does not define __FMA__ but may emit FMA */
#endif
#if defined(__BMI__)
    m |= CRX_ISA_BMI;
#endif
#if defined(__BMI2__)
    m |= CRX_ISA_BMI2;
#endif
#if defined(__F16C__)
    m |= CRX_ISA_F16C;
#endif
#if defined(__POPCNT__)
    m |= CRX_ISA_POPCNT;
#endif
#if defined(__AVX512F__)
    m |= CRX_ISA_AVX512F;
#endif
#if defined(__AVX512CD__)
    m |= CRX_ISA_AVX512CD;
#endif
#if defined(__AVX512BW__)
    m |= CRX_ISA_AVX512BW;
#endif
#if defined(__AVX512DQ__)
    m |= CRX_ISA_AVX512DQ;
#endif
#if defined(__AVX512VL__)
    m |= CRX_ISA_AVX512VL;
#endif
#if defined(__AVX512VBMI__)
    m |= CRX_ISA_AVX512VBMI;
#endif
#if defined(__AVX512VBMI2__)
    m |= CRX_ISA_AVX512VBMI2;
#endif
#if defined(__AVX512VNNI__)
    m |= CRX_ISA_AVX512VNNI;
#endif
#if defined(__AVX512BITALG__)
    m |= CRX_ISA_AVX512BITALG;
#endif
#if defined(__AVX512VPOPCNTDQ__)
    m |= CRX_ISA_AVX512VPOPCNTDQ;
#endif
#if defined(__AVX512IFMA__)
    m |= CRX_ISA_AVX512IFMA;
#endif
#if defined(__AVX512BF16__)
    m |= CRX_ISA_AVX512BF16;
#endif
    return m;
}
