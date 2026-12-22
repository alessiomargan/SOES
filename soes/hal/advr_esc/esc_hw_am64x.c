/*
 * SOES ESC hardware adapter for AM64x ICSSG EtherCAT SubDevice firmware.
 *
 * This is the SOES-facing transport layer. SoC, PHY, PRU firmware and board
 * initialization remain in tiescsoc.c and the application startup.
 */
//#include "cc.h"
//#include "esc_hw.h"
#include <soes/esc.h>
#include "tiescbsp.h"
//#include "tieschw.h"

#include "soes/esc_eep.h"

extern PRUICSS_Handle pruIcss1Handle;
extern uint32_t pd_read_addr_err;
extern uint32_t pd_write_addr_err;

static PRUICSS_Handle escHwPruIcssHandle;

int bRunApplication;

static inline void ESC_refreshALEvent(void) {

	uint16_t alEvent;
	alEvent = bsp_read_word_isr(escHwPruIcssHandle, ESCREG_ALEVENT);
    CC_ATOMIC_SET(ESCvar.ALevent, etohs(alEvent));
	return;
}

static void Esc_readmbx(uint8_t *data, uint16_t address, uint16_t len)
{
    bsp_pdi_mbx_read_start(escHwPruIcssHandle);
    bsp_read(escHwPruIcssHandle, data, address, len);

    if(len >= (MBX0_sml - 2U))
    {
        bsp_pdi_mbx_read_complete(escHwPruIcssHandle);
    }
}

static void Esc_readRxPdo(uint8_t *data, uint16_t address, uint16_t len)
{
    int16_t smIndex;
    uint16_t actualAddress =
        bsp_get_process_data_address(escHwPruIcssHandle, address, len, &smIndex);

    if(actualAddress < ESC_ADDR_MEMORY)
    {
        pd_read_addr_err++;
        return;
    }

    bsp_read(escHwPruIcssHandle, data, actualAddress, len);
    bsp_process_data_access_complete(escHwPruIcssHandle, address, len, smIndex);
}

static void Esc_writembx(uint8_t *data, uint16_t address, uint16_t len)
{
    if((bsp_read_byte(escHwPruIcssHandle, ESC_ADDR_SM1_STATUS) &
        SM_STATUS_MBX_FULL) != 0U)
    {
        return;
    }

    bsp_pdi_mbx_write_start(escHwPruIcssHandle);
    bsp_write(escHwPruIcssHandle, data, address, len);

    if(len >= (MBX1_sml - 2U))
    {
        bsp_pdi_mbx_write_complete(escHwPruIcssHandle);
    }
}

static void Esc_writeTxPdo(uint8_t *data, uint16_t address, uint16_t len)
{
    int16_t smIndex;
    uint16_t actualAddress =
        bsp_get_process_data_address(escHwPruIcssHandle, address, len, &smIndex);

    if(actualAddress < ESC_ADDR_MEMORY)
    {
        pd_write_addr_err++;
        return;
    }

    bsp_write(escHwPruIcssHandle, data, actualAddress, len);
    bsp_process_data_access_complete(escHwPruIcssHandle, address, len, smIndex);
}

void ESC_read(uint16_t address, void *buf, uint16_t len)
{
    switch(address)
    {
        case MBX0_sma:
            Esc_readmbx((uint8_t *)buf, address, len);
            break;

        case SM2_sma:
            Esc_readRxPdo((uint8_t *)buf, address, len);
            break;

        case ESCREG_SM0:
        case ESCREG_SM1:
        case ESCREG_SM2:
        case ESCREG_SM3:
            bsp_read(escHwPruIcssHandle, (uint8_t *)buf, address, len);
            if(len > 5U)
            {
                uint8_t sm = (uint8_t)((address - ESC_ADDR_SYNCMAN) >> 3U);
                bsp_pdi_post_read_indication(
                    escHwPruIcssHandle,
                    (uint16_t)(ESCREG_SM0ACTIVATE + ((uint16_t)sm << 3U)),
                    sizeof(uint8_t));
            }
            break;

        default:
            switch(len)
            {
                case 1U:
                    *(uint8_t *)buf = bsp_read_byte(escHwPruIcssHandle, address);
                    break;
                case 2U:
                    *(uint16_t *)buf = bsp_read_word(escHwPruIcssHandle, address);
                    break;
                case 4U:
                    *(uint32_t *)buf = bsp_read_dword(escHwPruIcssHandle, address);
                    break;
                default:
                    bsp_read(escHwPruIcssHandle, (uint8_t *)buf, address, len);
                    bsp_pdi_post_read_indication(escHwPruIcssHandle, address, len);
                    break;
            }
            break;
    }

    //alEvent = bsp_read_word_isr(escHwPruIcssHandle, ESCREG_ALEVENT);
    //CC_ATOMIC_SET(ESCvar.ALevent, etohs(alEvent));
    ESC_refreshALEvent();
}

void ESC_write(uint16_t address, void *buf, uint16_t len)
{
    switch(address)
    {
        case MBX1_sma:
            if(len != 1U)
            {
                Esc_writembx((uint8_t *)buf, address, len);
            }
            else
            {
                bsp_pdi_mbx_write_start(escHwPruIcssHandle);
            }
            break;

        case (MBX1_sma + MBX1_sml - 1U):
            bsp_write_byte(escHwPruIcssHandle, *(uint8_t *)buf, address);
            bsp_pdi_mbx_write_complete(escHwPruIcssHandle);
            break;

        case SM3_sma:
            Esc_writeTxPdo((uint8_t *)buf, address, len);
            break;

        default:
            switch(len)
            {
                case 1U:
                {
                    uint8_t value = *(uint8_t *)buf;
                    bsp_write_byte(escHwPruIcssHandle, value, address);
                    bsp_pdi_write_indication(
                        escHwPruIcssHandle, address, sizeof(value), value);
                    break;
                }
                case 2U:
                {
                    uint16_t value = *(uint16_t *)buf;
                    bsp_write_word(escHwPruIcssHandle, value, address);
                    bsp_pdi_write_indication(
                        escHwPruIcssHandle, address, sizeof(value), value);
                    break;
                }
                case 4U:
                {
                    uint32_t value = *(uint32_t *)buf;
                    bsp_write_dword(escHwPruIcssHandle, value, address);
                    bsp_pdi_write_indication(
                        escHwPruIcssHandle, address, sizeof(value), (uint16_t)value);
                    break;
                }
                default:
                    bsp_write(escHwPruIcssHandle, (uint8_t *)buf, address, len);
                    bsp_pdi_write_indication(escHwPruIcssHandle, address, len, 0U);
                    break;
            }
            break;
    }

    //alEvent = bsp_read_word_isr(escHwPruIcssHandle, ESCREG_ALEVENT);
    //CC_ATOMIC_SET(ESCvar.ALevent, etohs(alEvent));
    ESC_refreshALEvent();
}

void ESC_interrupt_enable(uint32_t mask)
{
    uint32_t current =
        bsp_read_dword_isr(escHwPruIcssHandle, ESCREG_ALEVENTMASK);
    bsp_write_dword(escHwPruIcssHandle, mask | current, ESCREG_ALEVENTMASK);
}

void ESC_interrupt_disable(uint32_t mask)
{
    uint32_t current =
        bsp_read_dword_isr(escHwPruIcssHandle, ESCREG_ALEVENTMASK);
    bsp_write_dword(escHwPruIcssHandle, (~mask) & current, ESCREG_ALEVENTMASK);
}

void ESC_eep_handler(void)
{
    EEP_process();
}

void Sync0_Isr(void)
{
}

void Sync1_Isr(void)
{
}

volatile uint32_t gPdiEventCount;

void PDI_Isr(void)
{
    gPdiEventCount++;
    
    uint16_t alEvent =
        bsp_read_word_isr(escHwPruIcssHandle, ESCREG_ALEVENT);
    CC_ATOMIC_SET(ESCvar.ALevent, etohs(alEvent));

    if((ESCvar.ALevent & (ESCREG_ALEVENT_SM2 | ESCREG_ALEVENT_SM3)) != 0U)
    {
        // TODO check if call
#if 0 
        DIG_process(DIG_PROCESS_OUTPUTS_FLAG |
                    DIG_PROCESS_APP_HOOK_FLAG |
                    DIG_PROCESS_INPUTS_FLAG);
#endif
    }
}

void ESC_init(const esc_cfg_t *config)
{
    (void)config;
    escHwPruIcssHandle = pruIcss1Handle;
    
    EEP_init();
    
    bsp_set_sm_properties(escHwPruIcssHandle, 0U, MBX0_sma, MBX0_sml);
    bsp_set_sm_properties(escHwPruIcssHandle, 1U, MBX1_sma, MBX1_sml);
    bsp_set_sm_properties(escHwPruIcssHandle, 2U, SM2_sma, (uint16_t)(MAX_RXPDO_SIZE * 3U));
    bsp_set_sm_properties(escHwPruIcssHandle, 3U, SM3_sma, (uint16_t)(MAX_TXPDO_SIZE * 3U));

    uint32_t eventMask =
        ESCREG_ALEVENT_CONTROL  |
        ESCREG_ALEVENT_SMCHANGE |
        ESCREG_ALEVENT_EEP      |
        ESCREG_ALEVENT_SM0      |
        ESCREG_ALEVENT_SM1;
    bsp_write_dword(escHwPruIcssHandle, eventMask, ESCREG_ALEVENTMASK);

    uint32_t readback =
    bsp_read_dword_isr(escHwPruIcssHandle, ESCREG_ALEVENTMASK);

    DPRINT("AL event mask = 0x%08x\r\n", readback);
}
