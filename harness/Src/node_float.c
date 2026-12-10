/*
 * float -> double conversion without the compiler library's double code.
 *
 * Calling node_log("%f", x) with a float x converts the float to a double at the call site (C does that for "..."), with
 * the library routine __aeabi_f2d. In the compiler library that routine sits in the same object file as the double
 * addition, subtraction and integer conversions, so using it links all of them: several KB of software double math
 * that nothing calls. This file defines __aeabi_f2d itself (a few bit operations), so the library one is not linked.
 * The result is exact, like the library's. Only the board build has it: the PC simulator uses the PC's own.
 */
#include <stdint.h>

#if defined(__arm__)
uint64_t __aeabi_f2d(uint32_t f);

uint64_t __aeabi_f2d(uint32_t f)
{
    uint64_t sign = (uint64_t)(f >> 31) << 63;
    uint32_t e = (f >> 23) & 0xFFU;
    uint32_t m = f & 0x7FFFFFU;

    if (e == 0xFFU) {                                   /* infinity or NaN: the payload stays */
        return sign | (0x7FFULL << 52) | ((uint64_t)m << 29);
    }
    if (e == 0U) {
        uint32_t p;

        if (m == 0U) {
            return sign;                                /* +0 or -0 */
        }
        p = 31U - (uint32_t)__builtin_clz(m);           /* a subnormal float is a normal double: m * 2^-149 */
        return sign | ((uint64_t)(p + 874U) << 52) | ((uint64_t)((m << (23U - p)) & 0x7FFFFFU) << 29);
    }
    return sign | ((uint64_t)(e + 896U) << 52) | ((uint64_t)m << 29);
}
#endif
