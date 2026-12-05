#ifndef PROTOCOL_H
#define PROTOCOL_H
#include <stdbool.h>
#include <stdint.h>
#define PROTOCOL_LINE_BYTES 80U
typedef enum {
    CMD_NONE, CMD_HELP, CMD_STATUS, CMD_RAW, CMD_SET_V, CMD_SET_I,
    CMD_OUTPUT, CMD_INPUT, CMD_CLEAR, CMD_ZERO, CMD_SAVE, CMD_DEFAULTS,
    CMD_STREAM, CMD_CAL_VDDA, CMD_CAL_VIN, CMD_CAL_VOUT, CMD_CAL_IIN, CMD_CAL_IOUT,
    CMD_CAL_IIN_Q15
} command_kind_t;
typedef struct { command_kind_t kind; int32_t value; } command_t;
bool protocol_parse(const char *line, command_t *out);
#endif
