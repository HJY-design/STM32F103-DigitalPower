#ifndef PSU_FAST_DIV_H
#define PSU_FAST_DIV_H
#include <stdint.h>
#include "psu_config.h"

#if PSU_MAX_POWER || PSU_PD_SUPPLY
/* 保持完整64位整数商。移位距离恒为1，避免ARMCC microlib的可变移位
 * 辅助调用；实际迭代数取决于商的位数。有效调用的分母均严格大于0。
 * 除零返回全1作为无效结果，不用于正常测量/预算。
 */
static uint64_t psu_div_u64(uint64_t numerator, uint64_t denominator)
{
    uint64_t scaled, bit = 1, quotient = 0;
    if (!denominator) return UINT64_MAX;
    if (numerator < denominator) return 0;
    if (((numerator | denominator) >> 32) == 0)
        return (uint32_t)numerator / (uint32_t)denominator;
    scaled = denominator;
    while (scaled <= (numerator >> 1)) {
        scaled <<= 1;
        bit <<= 1;
    }
    do {
        if (numerator >= scaled) {
            numerator -= scaled;
            quotient |= bit;
        }
        scaled >>= 1;
        bit >>= 1;
    } while (bit);
    return quotient;
}
/* 正分母的有符号除法，负数仍向零截断；也覆盖INT64_MIN。 */
static __inline int64_t psu_div_s64(int64_t numerator, uint64_t denominator)
{
    uint64_t quotient;
    if (numerator >= 0) return (int64_t)psu_div_u64((uint64_t)numerator, denominator);
    quotient = psu_div_u64((uint64_t)(-(numerator + 1)) + 1U, denominator);
    return quotient ? -(int64_t)(quotient - 1U) - 1 : 0;
}
#else
#define psu_div_u64(numerator, denominator) ((numerator) / (denominator))
#define psu_div_s64(numerator, denominator) ((numerator) / (int64_t)(denominator))
#endif
#endif
