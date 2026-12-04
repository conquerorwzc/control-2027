/* H723 / wheel_legged_rl only. Startup calls __libc_init_array before main,
 * so this runs before HAL, RTOS, peripheral DMA or any network inference. */
#include "stm32h7xx_hal.h"

static void __attribute__((constructor(101))) WheelLegEnableCaches(void)
{
    /* The FLASH linker script places .data/.bss, heaps and stacks in AXI SRAM.
     * DMA buffers include heap-embedded UART RX buffers and SPI caller memory:
     * making only the VOFA TX array coherent would not protect those. */
    MPU_Region_InitTypeDef region = {0};
    region.Enable = MPU_REGION_ENABLE;
    region.Number = MPU_REGION_NUMBER0;
    region.BaseAddress = 0x24000000u;
    region.Size = MPU_REGION_SIZE_512KB;
    region.SubRegionDisable = 0xe0u; /* first 5 x 64 KiB = the physical 320 KiB */
    region.TypeExtField = MPU_TEX_LEVEL1; /* normal, non-cacheable: TEX/C/B = 1/0/0 */
    region.AccessPermission = MPU_REGION_FULL_ACCESS;
    region.DisableExec = MPU_INSTRUCTION_ACCESS_ENABLE; /* linker permits .RamFunc */
#ifdef RL_CACHEABLE_D1
    /* Normal WB/WA, non-shareable: Cortex-M7 can cache the activations and heap. */
    region.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
    region.IsCacheable = MPU_ACCESS_CACHEABLE;
    region.IsBufferable = MPU_ACCESS_BUFFERABLE;
#else
    region.IsShareable = MPU_ACCESS_SHAREABLE;
    region.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
    region.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

#endif
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0u)
        SCB_DisableDCache(); /* clean/invalidate if a bootloader left it enabled */
    HAL_MPU_Disable();
    HAL_MPU_ConfigRegion(&region);
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
    SCB_EnableICache();
    SCB_EnableDCache();
    __DSB();
    __ISB();
}
