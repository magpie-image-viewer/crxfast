/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast isa_probe.h - the instruction-set bits shared by isa_probe.cpp and cpucheck.cpp. Plain C, no includes:
 * cpucheck.cpp must stay free of code the compiler could vectorise for the target ISA. */
#ifndef CRXFAST_ISA_PROBE_H
#define CRXFAST_ISA_PROBE_H

#define CRX_ISA_AVX (1u << 0)
#define CRX_ISA_AVX2 (1u << 1)
#define CRX_ISA_FMA (1u << 2)
#define CRX_ISA_BMI (1u << 3)
#define CRX_ISA_BMI2 (1u << 4)
#define CRX_ISA_F16C (1u << 5)
#define CRX_ISA_POPCNT (1u << 6)
#define CRX_ISA_AVX512F (1u << 7)
#define CRX_ISA_AVX512CD (1u << 8)
#define CRX_ISA_AVX512BW (1u << 9)
#define CRX_ISA_AVX512DQ (1u << 10)
#define CRX_ISA_AVX512VL (1u << 11)
#define CRX_ISA_AVX512VBMI (1u << 12)
#define CRX_ISA_AVX512VBMI2 (1u << 13)
#define CRX_ISA_AVX512VNNI (1u << 14)
#define CRX_ISA_AVX512BITALG (1u << 15)
#define CRX_ISA_AVX512VPOPCNTDQ (1u << 16)
#define CRX_ISA_AVX512IFMA (1u << 17)
#define CRX_ISA_AVX512BF16 (1u << 18)

#ifdef __cplusplus
extern "C" {
#endif
unsigned crx_isa_built(void);
#ifdef __cplusplus
}
#endif

#endif
