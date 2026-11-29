#ifndef WATCH_CONFIG_RAM_BD_H
#define WATCH_CONFIG_RAM_BD_H

/* config_ram_bd 是供 LittleFS 测试使用的 RAM 块设备。
 * 用 g_image 模拟 Flash 内容，提供按块读取、编程、擦除和同步接口。
 * 擦除将模拟块恢复为 0xFF，编程按 NOR 的规则检查位变化。
 * LittleFS 可以在这块 RAM 上格式化、挂载和测试 A/B 配置的保存与恢复。
 */

#include "lfs.h"
#include "config_test.h"
const struct lfs_config *config_ram_bd_prepare(void);

#if WATCH_CONFIG_TEST_ENABLE
int config_ram_bd_test_begin_write_fail(void);
void config_ram_bd_test_end_write_fail(uint32_t *prog, uint32_t *erase);
#endif

#endif