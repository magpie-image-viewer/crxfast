/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast cpucheck.cpp - run-time check that this CPU can run the library.
 *
 * A -march=native (or any -march above the CPU) build contains instructions an older CPU cannot execute, and the
 * first one raises SIGILL. isa_probe.cpp (compiled for the target ISA) reports which instruction sets the build
 * uses; this file compares them with what the running CPU and OS support and returns an error message instead.
 *
 * THIS FILE IS COMPILED WITHOUT THE TARGET ISA FLAGS (see CMakeLists.txt) and includes only C headers, so no
 * instruction in it can be one the CPU lacks. Keep it that way: no std::string, no templates, no imgcore.
 *
 * crx_cpu_error() runs before every export (crx_api in internal.h). Under GCC and Clang it also runs as the
 * first constructor of the library (priority 101, before the static initialisers of the other files, which are
 * compiled for the target ISA) and prints the message to stderr, so a mismatch is named even when a later
 * initialiser would fault. The environment variable CRXFAST_TEST_CPU_FAIL (non-empty, not "0") makes every feature
 * of the build count as missing, for tests of the message.
 */
#include "isa_probe.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(__x86_64__) || defined(__i386__) || defined(_M_X64) || defined(_M_IX86)
#define CRX_X86 1
#endif

#if defined(CRX_X86) && !defined(__GNUC__) && !defined(__clang__) && defined(_MSC_VER)
#include <intrin.h>
#endif

struct IsaName {
    unsigned bit;
    const char *name;
};

static const IsaName ISA_NAMES[] = {
    {CRX_ISA_AVX, "avx"},
    {CRX_ISA_AVX2, "avx2"},
    {CRX_ISA_FMA, "fma"},
    {CRX_ISA_BMI, "bmi"},
    {CRX_ISA_BMI2, "bmi2"},
    {CRX_ISA_F16C, "f16c"},
    {CRX_ISA_POPCNT, "popcnt"},
    {CRX_ISA_AVX512F, "avx512f"},
    {CRX_ISA_AVX512CD, "avx512cd"},
    {CRX_ISA_AVX512BW, "avx512bw"},
    {CRX_ISA_AVX512DQ, "avx512dq"},
    {CRX_ISA_AVX512VL, "avx512vl"},
    {CRX_ISA_AVX512VBMI, "avx512vbmi"},
    {CRX_ISA_AVX512VBMI2, "avx512vbmi2"},
    {CRX_ISA_AVX512VNNI, "avx512vnni"},
    {CRX_ISA_AVX512BITALG, "avx512bitalg"},
    {CRX_ISA_AVX512VPOPCNTDQ, "avx512vpopcntdq"},
    {CRX_ISA_AVX512IFMA, "avx512ifma"},
    {CRX_ISA_AVX512BF16, "avx512bf16"},
};

/* the bits of crx_isa_built() this CPU (and the OS, which must save the vector registers) supports */
static unsigned cpu_supported(void)
{
#if defined(CRX_X86) && (defined(__GNUC__) || defined(__clang__))
    unsigned m = 0;
    __builtin_cpu_init();
    if (__builtin_cpu_supports("avx")) m |= CRX_ISA_AVX;
    if (__builtin_cpu_supports("avx2")) m |= CRX_ISA_AVX2;
    if (__builtin_cpu_supports("fma")) m |= CRX_ISA_FMA;
    if (__builtin_cpu_supports("bmi")) m |= CRX_ISA_BMI;
    if (__builtin_cpu_supports("bmi2")) m |= CRX_ISA_BMI2;
    if (__builtin_cpu_supports("f16c")) m |= CRX_ISA_F16C;
    if (__builtin_cpu_supports("popcnt")) m |= CRX_ISA_POPCNT;
    if (__builtin_cpu_supports("avx512f")) m |= CRX_ISA_AVX512F;
    if (__builtin_cpu_supports("avx512cd")) m |= CRX_ISA_AVX512CD;
    if (__builtin_cpu_supports("avx512bw")) m |= CRX_ISA_AVX512BW;
    if (__builtin_cpu_supports("avx512dq")) m |= CRX_ISA_AVX512DQ;
    if (__builtin_cpu_supports("avx512vl")) m |= CRX_ISA_AVX512VL;
    if (__builtin_cpu_supports("avx512vbmi")) m |= CRX_ISA_AVX512VBMI;
    if (__builtin_cpu_supports("avx512vbmi2")) m |= CRX_ISA_AVX512VBMI2;
    if (__builtin_cpu_supports("avx512vnni")) m |= CRX_ISA_AVX512VNNI;
    if (__builtin_cpu_supports("avx512bitalg")) m |= CRX_ISA_AVX512BITALG;
    if (__builtin_cpu_supports("avx512vpopcntdq")) m |= CRX_ISA_AVX512VPOPCNTDQ;
    if (__builtin_cpu_supports("avx512ifma")) m |= CRX_ISA_AVX512IFMA;
    if (__builtin_cpu_supports("avx512bf16")) m |= CRX_ISA_AVX512BF16;
    return m;
#elif defined(CRX_X86) && defined(_MSC_VER)
    /* MSVC: CPUID plus XGETBV (the OS must save the ymm and zmm state). Only the sets /arch:AVX2 and /arch:AVX512
     * emit are tested (avx, avx2, fma, bmi, bmi2, f16c, popcnt, avx512 f/cd/bw/dq/vl). */
    unsigned m = 0;
    int r[4];
    __cpuid(r, 0);
    const int nmax = r[0];
    if (nmax < 1) return 0;
    __cpuid(r, 1);
    const unsigned c1 = (unsigned)r[2];
    if (c1 & (1u << 23)) m |= CRX_ISA_POPCNT;
    unsigned long long xcr0 = 0;
    if (c1 & (1u << 27)) xcr0 = _xgetbv(0); /* OSXSAVE */
    const int ymm = (xcr0 & 6) == 6, zmm = (xcr0 & 0xE6) == 0xE6;
    if (ymm && (c1 & (1u << 28))) m |= CRX_ISA_AVX;
    if (ymm && (c1 & (1u << 12))) m |= CRX_ISA_FMA;
    if (ymm && (c1 & (1u << 29))) m |= CRX_ISA_F16C;
    if (nmax >= 7) {
        __cpuidex(r, 7, 0);
        const unsigned b7 = (unsigned)r[1];
        if (b7 & (1u << 3)) m |= CRX_ISA_BMI;
        if (b7 & (1u << 8)) m |= CRX_ISA_BMI2;
        if (ymm && (b7 & (1u << 5))) m |= CRX_ISA_AVX2;
        if (zmm && (b7 & (1u << 16))) m |= CRX_ISA_AVX512F;
        if (zmm && (b7 & (1u << 28))) m |= CRX_ISA_AVX512CD;
        if (zmm && (b7 & (1u << 30))) m |= CRX_ISA_AVX512BW;
        if (zmm && (b7 & (1u << 17))) m |= CRX_ISA_AVX512DQ;
        if (zmm && (b7 & (1u << 31))) m |= CRX_ISA_AVX512VL;
    }
    return m;
#else
    return ~0u; /* not x86 (or no way to ask): the probe reports no x86 feature, nothing to check */
#endif
}

static int env_forced_fail(void)
{
    const char *e = getenv("CRXFAST_TEST_CPU_FAIL");
    return e && *e && strcmp(e, "0") != 0;
}

static char g_msg[512];

/* fills g_msg and returns it when a feature of the build is missing; NULL otherwise */
static const char *compute_error(void)
{
    const unsigned built = crx_isa_built();
    const int forced = env_forced_fail();
    const unsigned missing = forced ? built : built & ~cpu_supported();
    if (!missing && !forced) return NULL;
    char list[256];
    list[0] = 0;
    for (size_t i = 0; i < sizeof ISA_NAMES / sizeof ISA_NAMES[0]; i++) {
        if (!(missing & ISA_NAMES[i].bit)) continue;
        if (list[0]) strncat(list, " ", sizeof list - strlen(list) - 1);
        strncat(list, ISA_NAMES[i].name, sizeof list - strlen(list) - 1);
    }
    if (!list[0]) strcpy(list, "no feature (test)");
    const char *what = (missing & CRX_ISA_AVX512F) ? "AVX-512"
                       : (missing & CRX_ISA_AVX2)  ? "AVX2"
                                                   : "a newer instruction set";
    snprintf(g_msg, sizeof g_msg,
             "%sthis crxfast build needs %s (%s) which this CPU lacks; rebuild with CRXFAST_MARCH=x86-64-v3 or "
             "native on this machine",
             forced ? "CRXFAST_TEST_CPU_FAIL is set: " : "", what, list);
    return g_msg;
}

extern "C" const char *crx_cpu_error(void)
{
    static const char *const msg = compute_error(); /* C++11: initialised once, thread-safe */
    return msg;
}

#if defined(__GNUC__) || defined(__clang__)
/* priority 101: before the default-priority (65535) static initialisers of the files compiled for the target ISA */
__attribute__((constructor(101))) static void crx_cpu_check_at_load(void)
{
    const char *m = crx_cpu_error();
    if (m) fprintf(stderr, "crxfast: %s\n", m);
}
#endif
