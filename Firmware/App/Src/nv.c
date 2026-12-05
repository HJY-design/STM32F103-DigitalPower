#include "nv.h"
#include <string.h>
#include <stddef.h>

uint32_t nv_crc32(const void *data, unsigned n)
{
    const uint8_t *bytes = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFUL; unsigned i;
    while (n--) {
        crc ^= *bytes++;
        for (i = 0; i < 8U; ++i) crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320UL : 0U);
    }
    return ~crc;
}
void nv_make(nv_record_t *r, const psu_t *p, uint32_t sequence)
{
    memset(r, 0, sizeof(*r));
    r->magic = NV_MAGIC; r->schema = NV_SCHEMA; r->sequence = sequence;
    r->cal = p->cal; r->voltage_mv = p->voltage_set_mv; r->current_ma = p->current_set_ma;
    r->crc = nv_crc32(r, (unsigned)offsetof(nv_record_t, crc));
    r->commit = NV_COMMIT;
}
bool nv_valid(const nv_record_t *r)
{
    const psu_calibration_t *c = &r->cal;
    if (r->magic != NV_MAGIC || r->schema != NV_SCHEMA || r->commit != NV_COMMIT ||
        r->crc != nv_crc32(r, (unsigned)offsetof(nv_record_t, crc))) return false;
    if (r->voltage_mv < PSU_VOLTAGE_MIN_MV || r->voltage_mv > PSU_VOLTAGE_MAX_MV ||
        r->current_ma < PSU_CURRENT_MIN_MA || r->current_ma > PSU_CURRENT_MAX_MA) return false;
    if (c->vrefint_uv < 1100000UL || c->vrefint_uv > 1300000UL ||
        c->zero_iout < 1600U || c->zero_iout > 2500U || c->zero_iin < 1600U || c->zero_iin > 2500U)
        return false;
    return c->vin_gain_q15 >= 24576U && c->vin_gain_q15 <= 40960U &&
           c->vout_gain_q15 >= 24576U && c->vout_gain_q15 <= 40960U &&
           c->iin_gain_q15 >= 24576U && c->iin_gain_q15 <= 40960U &&
           c->iout_gain_q15 >= 24576U && c->iout_gain_q15 <= 40960U;
}
int nv_choose(const nv_record_t *a, const nv_record_t *b)
{
    bool va = nv_valid(a), vb = nv_valid(b);
    if (!va) return vb ? 1 : -1;
    if (!vb) return 0;
    /* 序号允许回绕；两个连续保存记录的距离不会达到 2^31。 */
    return (int32_t)(b->sequence - a->sequence) > 0 ? 1 : 0;
}
