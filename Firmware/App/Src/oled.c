#include "oled.h"
#include "board.h"
#include <string.h>

static uint8_t address, framebuffer[8][128], dirty;
/* 绘制与发送各用一帧。发送中的页面不能被下一次UI更新改写，
 * 也不能在发送旧页后清掉新一帧的dirty标记。 */
static uint8_t sending[8][128], sending_dirty;
static unsigned page, column;

/* 自带紧凑 ASCII 5×7 字形，显示不用字体文件或动态内存。 */
static const uint8_t digits[10][5] = {
    {0x3E,0x51,0x49,0x45,0x3E},{0,0x42,0x7F,0x40,0},{0x42,0x61,0x51,0x49,0x46},
    {0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},{0x36,0x49,0x49,0x49,0x36},
    {0x06,0x49,0x49,0x29,0x1E}
};
static const uint8_t letters[26][5] = {
    {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},{0,0x41,0x7F,0x41,0},
    {0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43}
};
static uint8_t glyph(char ch, unsigned x)
{
    if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 'a' + 'A');
    if (ch >= '0' && ch <= '9') return digits[ch - '0'][x];
    if (ch >= 'A' && ch <= 'Z') return letters[ch - 'A'][x];
    if (ch == '.') return x == 2U ? 0x60U : 0U;
    if (ch == '-') return 0x08U;
    if (ch == '>') { const uint8_t g[] = {0x41,0x22,0x14,0x08,0}; return g[x]; }
    if (ch == '?') { const uint8_t g[] = {2,1,0x51,9,6}; return g[x]; }
    if (ch == ':') return x == 2U ? 0x36U : 0U;
    if (ch == '%') { const uint8_t g[] = {0x63,0x13,0x08,0x64,0x63}; return g[x]; }
    return 0;
}
static bool scl_high(void)
{
    uint32_t t = DWT->CYCCNT;
    board_i2c_scl(true);
    while (!board_i2c_read_scl()) if (DWT->CYCCNT - t > SystemCoreClock / 10000U) return false;
    board_delay_us(5); return true; /* 100kHz 附近，中断只会延长合法的时钟周期 */
}
static bool start(void)
{
    board_i2c_sda(true);
    if (!scl_high() || !board_i2c_read_sda()) return false;
    board_i2c_sda(false); board_delay_us(5); board_i2c_scl(false); return true;
}
static void stop(void)
{
    board_i2c_scl(false); board_i2c_sda(false); board_delay_us(5);
    (void)scl_high(); board_i2c_sda(true); board_delay_us(5);
}
static bool byte_write(uint8_t b)
{
    unsigned i; bool ack;
    for (i = 0; i < 8U; ++i) {
        board_i2c_sda((b & 0x80U) != 0); board_delay_us(5);
        if (!scl_high()) return false;
        board_i2c_scl(false); b <<= 1;
    }
    board_i2c_sda(true); board_delay_us(5);
    if (!scl_high()) return false;
    ack = !board_i2c_read_sda(); board_i2c_scl(false); return ack;
}
static bool transaction(uint8_t control, const uint8_t *data, unsigned count)
{
    unsigned i; bool ok = start();
    if (ok) ok = byte_write((uint8_t)(address << 1));
    if (ok) ok = byte_write(control);
    for (i = 0; ok && i < count; ++i) ok = byte_write(data[i]);
    stop(); return ok;
}
bool oled_init(void)
{
    unsigned i;
    /* 用户已确认64行显示完整：MUX=63、交替COM，固定128x64。 */
    static const uint8_t commands[] = {0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0,0x40,
        0x8D,0x14,0x20,2,0xA1,0xC8,0xDA,0x12,0x81,0x7F,0xD9,0xF1,0xDB,0x20,0xA4,0xA6,0x2E,0xAF};
    board_i2c_sda(true);
    for (i = 0; i < 9U; ++i) { board_i2c_scl(false); board_delay_us(5); if (!scl_high()) break; }
    stop(); address = 0x3C;
    if (!transaction(0, commands, sizeof(commands))) {
        address = 0x3D;
        if (!transaction(0, commands, sizeof(commands))) { address = 0; return false; }
    }
    memset(framebuffer, 0, sizeof(framebuffer));
    dirty = 0xFFU; sending_dirty = 0; page = column = 0;
    oled_line(0, "DIGITAL PSU");
    oled_line(2, PSU_ENABLE_CONTROL ? "OUTPUT OFF" : "CHECK - PWM OFF");
    return true;
}
uint8_t oled_address(void) { return address; }
static void update_page(unsigned row, const uint8_t *next)
{
    if (row >= OLED_HEIGHT / 8U) return;
    if (memcmp(framebuffer[row], next, 128U)) {
        memcpy(framebuffer[row], next, 128U); dirty |= (uint8_t)(1U << row);
    }
}
void oled_line(unsigned row, const char *text)
{
    uint8_t next[128] = {0}; unsigned x, c, n, length = 0;
    if (row >= OLED_HEIGHT / 8U) return;
    while (text[length] && length < 20U) ++length; /* 左右至少4像素留白。 */
    x = (128U - length * 6U) / 2U;
    for (n = 0; n < length; ++n) {
        for (c = 0; c < 5U; ++c) next[x + c] = glyph(*text, c);
        x += 6U; ++text;
    }
    update_page(row, next);
}
void oled_large_line(unsigned row, const char *text)
{
    uint8_t next[2][128] = {{0}}; unsigned length = 0, x, n, c, bit;
    if (row + 1U >= OLED_HEIGHT / 8U) return;
    while (text[length] && length < 10U) ++length;
    x = (128U - length * 12U) / 2U;
    for (n = 0; n < length; ++n) {
        for (c = 0; c < 5U; ++c) {
            uint8_t source = glyph(text[n], c); uint16_t stretched = 0;
            for (bit = 0; bit < 7U; ++bit) if (source & (1U << bit)) stretched |= (uint16_t)(3U << (bit * 2U));
            next[0][x] = next[0][x + 1U] = (uint8_t)stretched;
            next[1][x] = next[1][x + 1U] = (uint8_t)(stretched >> 8);
            x += 2U;
        }
        x += 2U;
    }
    update_page(row, next[0]); update_page(row + 1U, next[1]);
}
void oled_pair(unsigned row, const char *left, const char *right, bool select_left)
{
    uint8_t next[128] = {0}; const char *text; unsigned side, length, x, c, n;
    if (row >= OLED_HEIGHT / 8U) return;
    for (side = 0; side < 2U; ++side) {
        bool selected = side == 0U ? select_left : !select_left;
        text = side == 0U ? left : right; length = 0;
        while (text[length] && length < 9U) ++length;
        x = side * 64U + (64U - length * 6U) / 2U;
        if (selected) memset(&next[x - 3U], 0x7F, length * 6U + 6U);
        for (n = 0; n < length; ++n) {
            for (c = 0; c < 5U; ++c) {
                uint8_t source = glyph(text[n], c);
                next[x + c] = selected ? (uint8_t)(~source & 0x7FU) : source;
            }
            x += 6U;
        }
    }
    update_page(row, next);
}
void oled_poll(void)
{
    uint8_t commands[3]; unsigned scanned = 0, pages;
    if (!address) return;
    if (!sending_dirty) {
        if (!dirty) return;
        memcpy(sending, framebuffer, sizeof(sending));
        sending_dirty = dirty; dirty = 0; page = column = 0;
    }
    pages = OLED_HEIGHT / 8U;
    while (!(sending_dirty & (1U << page)) && scanned++ < pages) { page = (page + 1U) % pages; column = 0; }
    commands[0] = (uint8_t)(0xB0U | page); commands[1] = (uint8_t)(column & 15U);
    commands[2] = (uint8_t)(0x10U | (column >> 4));
    if (!transaction(0, commands, sizeof(commands)) || !transaction(0x40, &sending[page][column], 16U)) {
        address = 0; return; /* 失联立即放弃，串口仍可操作 */
    }
    column += 16U;
    if (column == 128U) { sending_dirty &= (uint8_t)~(1U << page); page = (page + 1U) % pages; column = 0; }
}
