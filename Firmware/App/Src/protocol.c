#include "protocol.h"
#include "psu_config.h"
#include <string.h>

static bool number(const char *s, int32_t *out)
{
    uint32_t n = 0;
    if (!*s) return false;
    while (*s) {
        unsigned d = (unsigned char)*s++ - '0';
        if (d > 9U || n > (2147483647UL - d) / 10U) return false;
        n = n * 10U + d;
    }
    *out = (int32_t)n; return true;
}
bool protocol_parse(const char *line, command_t *out)
{
    char buffer[PROTOCOL_LINE_BYTES], *word[4], *p; unsigned n = 0, len = 0;
    out->kind = CMD_NONE; out->value = 0;
    while (line[len]) if (++len >= sizeof(buffer)) return false;
    memcpy(buffer, line, len + 1U); p = buffer;
    while (*p) {
        while (*p == ' ' || *p == '\t') ++p;
        if (!*p) break;
        if (n == 4U) return false;
        word[n++] = p;
        while (*p && *p != ' ' && *p != '\t') ++p;
        if (*p) *p++ = 0;
    }
    if (n == 1U) {
        if (!strcmp(word[0], "help")) out->kind = CMD_HELP;
        else if (!strcmp(word[0], "status")) out->kind = CMD_STATUS;
        else if (!strcmp(word[0], "raw")) out->kind = CMD_RAW;
        else if (!strcmp(word[0], "clear")) out->kind = CMD_CLEAR;
        else if (!strcmp(word[0], "zero")) out->kind = CMD_ZERO;
        else if (!strcmp(word[0], "save")) out->kind = CMD_SAVE;
        else if (!strcmp(word[0], "defaults")) out->kind = CMD_DEFAULTS;
    } else if (n == 2U) {
        if (!strcmp(word[0], "output")) out->kind = CMD_OUTPUT;
        else if (!strcmp(word[0], "input")) out->kind = CMD_INPUT;
        else if (!strcmp(word[0], "stream")) out->kind = CMD_STREAM;
        if (!strcmp(word[1], "on")) out->value = 1;
        else if (!strcmp(word[1], "off")) out->value = 0;
        else out->kind = CMD_NONE;
    } else if (n == 3U && number(word[2], &out->value)) {
        if (!strcmp(word[0], "set")) {
            if (!strcmp(word[1], "v")) out->kind = CMD_SET_V;
            if (!strcmp(word[1], "i")) out->kind = CMD_SET_I;
        } else if (!strcmp(word[0], "cal")) {
            if (!strcmp(word[1], "vdda")) out->kind = CMD_CAL_VDDA;
            if (!strcmp(word[1], "vin")) out->kind = CMD_CAL_VIN;
            if (!strcmp(word[1], "vout")) out->kind = CMD_CAL_VOUT;
            if (!strcmp(word[1], "iin")) out->kind = CMD_CAL_IIN;
            if (!strcmp(word[1], "iout")) out->kind = CMD_CAL_IOUT;
#if PSU_BENCH_CURRENT_CAL
            if (!strcmp(word[1], "iin_q15")) out->kind = CMD_CAL_IIN_Q15;
#endif
        }
    }
    return out->kind != CMD_NONE;
}
