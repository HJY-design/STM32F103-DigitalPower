#ifndef OLED_H
#define OLED_H
#include <stdbool.h>
#include <stdint.h>
#define OLED_HEIGHT 64U
bool oled_init(void);
uint8_t oled_address(void);
void oled_line(unsigned row, const char *text);
void oled_large_line(unsigned row, const char *text); /* 10x14字形，占两页，居中。 */
void oled_pair(unsigned row, const char *left, const char *right, bool select_left);
void oled_poll(void); /* 每次最多写16列，分批刷新，避免长时间占用主循环 */
#endif
