/* GCC 使用自己的启动文件，提供无操作的 libc init/fini。
 * 固件没有 malloc、文件系统或 semihosting；串口输出直接调用 board_uart_write。
 */
#if defined(__GNUC__) && !defined(__ARMCC_VERSION)
void _init(void) {}
void _fini(void) {}
#endif
