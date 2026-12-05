#ifndef NV_H
#define NV_H
#include "psu_types.h"
#define NV_MAGIC 0x50535531UL
/* 27k/2k实装版本重新校准；不加载旧28k/2k版本的增益和设定值。 */
#define NV_SCHEMA 2UL
#define NV_COMMIT 0x434F4D54UL
/* 固定宽度数据，不保存 bool、运行状态或“输出开启”。 */
typedef struct {
    uint32_t magic, sequence, schema;
    psu_calibration_t cal;
    int32_t voltage_mv, current_ma;
    uint32_t crc, commit;
} nv_record_t;
uint32_t nv_crc32(const void *data, unsigned bytes);
void nv_make(nv_record_t *r, const psu_t *p, uint32_t sequence);
bool nv_valid(const nv_record_t *r);
int nv_choose(const nv_record_t *a, const nv_record_t *b);
bool store_load(psu_t *p);
bool store_save(const psu_t *p);
#endif
