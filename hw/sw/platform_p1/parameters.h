/* parameters.h -- no-OS AD9361 base addresses for this platform layer.
 * fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.
 */

#ifndef __PARAMETERS_H__
#define __PARAMETERS_H__

#define CF_AD9361_RX_BASEADDR       0
#define CF_AD9361_TX_BASEADDR       0
#define CF_AD9361_RX_DMA_BASEADDR   0
#define CF_AD9361_TX_DMA_BASEADDR   0
#define ADC_DDR_BASEADDR            0
#define DAC_DDR_BASEADDR            0

#define GPIO_DEVICE_ID              0
#define GPIO_RESET_PIN              124
#define GPIO_SYNC_PIN               -1
#define GPIO_CAL_SW1_PIN            -1
#define GPIO_CAL_SW2_PIN            -1
#define SPI_DEVICE_ID               0

#define PS_SPI0_PHYS                0xFF040000u
#define PS_GPIO_PHYS                0xFF0A0000u

#define AD9361_UIO_DEV              "/dev/mem"
#define AD9361_PHYS_BASE            0x99020000u
#define AD9361_MAP_SIZE             0x10000

#endif
