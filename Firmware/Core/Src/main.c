#include "app.h"

int main(void)
{
    bool ok = board_init();
    app_init(ok);
    for (;;) app_poll(); /* 处理 UI；1kHz 控制与硬件刹车由中断独立执行 */
}
