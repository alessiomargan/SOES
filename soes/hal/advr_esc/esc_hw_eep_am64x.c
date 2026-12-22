#include <stdint.h>
#include <string.h>

#include "soes/esc_eep.h"
#include "tiescbsp.h"

extern uint8_t eeprom_cache[TIESC_EEPROM_SIZE];

extern PRUICSS_Handle pruIcss1Handle;

void EEP_init(void)
{
    uint16_t eepControl =
        bsp_read_word_isr(pruIcss1Handle, ESCREG_EECONTSTAT);

    if ((eepControl & 0x0040U) != 0U)
    {
        EEP_set_read_size(8U);
        DebugP_log("SOES EEPROM read size: 8 bytes, CTRL=0x%04x\r\n",
                   eepControl);
    }
    else
    {
        EEP_set_read_size(4U);
        DebugP_log("SOES EEPROM read size: 4 bytes, CTRL=0x%04x\r\n",
                   eepControl);
    }
}

void EEP_hw_process(void)
{
    /*
     * EEPROM commands are handled by EEP_process().
     * The storage backend is TI FWHAL's eeprom_cache.
     */
}

int8_t EEP_read(uint32_t addr, uint8_t *data, uint16_t count)
{
    if ((data == NULL) ||
        (addr > TIESC_EEPROM_SIZE) ||
        (count > (TIESC_EEPROM_SIZE - addr)))
    {
        return 1;
    }

    memcpy(data, &eeprom_cache[addr], count);
    return 0;
}

int8_t EEP_write(uint32_t addr, uint8_t *data, uint16_t count)
{
    if ((data == NULL) ||
        (addr > TIESC_EEPROM_SIZE) ||
        (count > (TIESC_EEPROM_SIZE - addr)))
    {
        return 1;
    }

    memcpy(&eeprom_cache[addr], data, count);
    return 0;
}