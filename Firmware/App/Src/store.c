#include "nv.h"
#include "board.h"
#include <stddef.h>
#include <string.h>

bool store_load(psu_t *p)
{
    const nv_record_t *a = (const nv_record_t *)PSU_NV_PAGE0;
    const nv_record_t *b = (const nv_record_t *)PSU_NV_PAGE1;
    int selected = nv_choose(a, b); const nv_record_t *r;
    if (selected < 0) return false;
    r = selected == 0 ? a : b;
    p->cal = r->cal; p->voltage_set_mv = r->voltage_mv; p->current_set_ma = r->current_ma;
    /* 无论之前如何关机，启动状态始终 OFF。电流零点随后在关断时再测。 */
    return true;
}
bool store_save(const psu_t *p)
{
    const nv_record_t *a = (const nv_record_t *)PSU_NV_PAGE0;
    const nv_record_t *b = (const nv_record_t *)PSU_NV_PAGE1;
    nv_record_t record; FLASH_EraseInitTypeDef erase = {0};
    uint32_t address, failed_page = 0, seq = 1, key; unsigned offset;
    int selected = nv_choose(a, b); bool ok = true;
    if (!board_power_is_off() || p->requested_output || p->requested_input) return false;
    if (selected >= 0) seq = (selected == 0 ? a : b)->sequence + 1U;
    address = selected == 0 ? PSU_NV_PAGE1 : PSU_NV_PAGE0;
    nv_make(&record, p, seq);
    if (!nv_valid(&record)) return false;
    /* STM32F103 单 Bank 擦写会阻塞 Flash 取指，必须关断所有功率输出再做。
     * 保留上一页，提交字最后写；掉电后只加载 CRC 和提交字均正确的记录。
     */
    key = board_lock();
    if (!board_power_is_off()) { board_unlock(key); return false; }
    board_watchdog_feed();
    if (HAL_FLASH_Unlock() != HAL_OK) ok = false;
    erase.TypeErase = FLASH_TYPEERASE_PAGES; erase.PageAddress = address; erase.NbPages = 1;
    if (ok && HAL_FLASHEx_Erase(&erase, &failed_page) != HAL_OK) ok = false;
    for (offset = 0; ok && offset < sizeof(record); offset += 2U) {
        uint16_t half;
        memcpy(&half, (const uint8_t *)&record + offset, sizeof(half));
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, address + offset, half) != HAL_OK) ok = false;
    }
    HAL_FLASH_Lock(); board_unlock(key);
    return ok && nv_valid((const nv_record_t *)address);
}
