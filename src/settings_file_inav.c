/* SPDX-License-Identifier: GPL-3.0-or-later
 * @impl [SPEC-IR-26] docs/SPECIFICATION.md
 * INAV makes and checks the settings in memory (eepromData); only the file behind them is replaced, through the linker (--wrap). */
// @from inav config/config_streamer_file.c: configFileSetPath, config_streamer_impl_unlock, config_streamer_impl_lock, config_streamer_impl_write_word | different [SPEC-IR-26]: written by a second thread, replaced whole; read only once
// @from inav target/SITL/target.c: systemReset | different [SPEC-IR-26]: waits for the settings file first
#include <stdio.h>
#include <string.h>
#include "platform.h"
#include "common/utils.h"
#include "config/config_eeprom.h"
#include "config/config_streamer.h"
#include "inav_port.h"

extern uint8_t eepromData[EEPROM_SIZE];
_Static_assert(EEPROM_SIZE <= ABX_SETTINGS_MAX, "ABX_SETTINGS_MAX is too small");
_Static_assert(CONFIG_STREAMER_BUFFER_SIZE == 4, "INAV writes its settings in other pieces");
static char path[260] = EEPROM_FILENAME;
static bool loaded;

bool __wrap_configFileSetPath(char *p)
{
    if (!p || strlen(p) >= sizeof(path)) return false;
    strcpy(path, p);
    return true;
}
void __wrap_config_streamer_impl_unlock(void)
{
    if (loaded) return;                                   /* memory is right from here on; the file follows it */
    loaded = true;
    const int size = abx_settings_load(path, eepromData, EEPROM_SIZE);
    if (size == 0) fprintf(stderr, "[SETTINGS] no file %s yet\n", path);
    else if (size > 0 && isEEPROMContentValid()) fprintf(stderr, "[SETTINGS] loaded %s\n", path);
    else {                                                /* INAV would write its defaults over it */
        abx_settings_set_aside();
        memset(eepromData, 0, EEPROM_SIZE);
    }
}
int __wrap_config_streamer_impl_write_word(config_streamer_t *c, config_streamer_buffer_align_type_t *buffer)
{
    const uintptr_t start = (uintptr_t)eepromData;
    if (c->address < start || c->address + sizeof(*buffer) > start + EEPROM_SIZE) return -1;
    memcpy((void *)c->address, buffer, sizeof(*buffer));
    c->address += CONFIG_STREAMER_BUFFER_SIZE;
    return 0;
}
void __wrap_config_streamer_impl_lock(void) { abx_settings_save(eepromData, EEPROM_SIZE); }

void __real_systemReset(void);
void __wrap_systemReset(void)
{
    abx_stop_motors();
    (void)abx_settings_finish();                          /* the program starts again and reads the file */
    abx_before_restart();
    __real_systemReset();
}
