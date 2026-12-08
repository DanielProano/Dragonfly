#include "dshot.h"
#include "stm32f4xx_ll_tim.h"
#include "stm32f4xx_ll_dma.h"
#include "stm32f4xx_ll_gpio.h"
#include <stdbool.h>
#include <stddef.h>

#define TIM3_CLK_HZ         84000000U
#define DSHOT_BIT_HZ        300000U
#define DSHOT_BIT_TICKS     (TIM3_CLK_HZ / DSHOT_BIT_HZ)

#define DSHOT_T1H_TICKS     ((DSHOT_BIT_TICKS * 3U) / 4U)
#define DSHOT_T0H_TICKS     ((DSHOT_BIT_TICKS * 3U) / 8U)

#define DSHOT_FRAME_BITS    16U
#define DSHOT_FRAME_GAP     2U
#define DSHOT_BURST_ROWS    (DSHOT_FRAME_BITS + DSHOT_FRAME_GAP)

#define DSHOT_GPIO       GPIOB
#define DSHOT_DMA        DMA1
#define DSHOT_DMA_STREAM LL_DMA_STREAM_2

static uint16_t dshot_throttle[NUM_DSHOT_CHANNELS];
static uint32_t dshot_burst_buffer[DSHOT_BURST_ROWS][NUM_DSHOT_CHANNELS];

static uint16_t dshot_encode_frame(uint16_t value) {
    uint16_t packet = (uint16_t) (value << 1);
    uint16_t csum = 0;
    uint16_t csum_data = packet;

    for (uint8_t i = 0; i < 3U; i++) {
        csum ^= csum_data;
        csum_data >>= 4;
    }

    csum &= 0xFU;

    return (uint16_t) ((packet << 4) | csum);
}

static void dshot_fill_burst_buffer(void) {
    uint16_t frame[NUM_DSHOT_CHANNELS];

    for (uint8_t ch = 0; ch < NUM_DSHOT_CHANNELS; ch++) {
        frame[ch] = dshot_encode_frame(dshot_throttle[ch]);
    }

    for (uint8_t bit = 0; bit < DSHOT_FRAME_BITS; bit++) {
        uint8_t shift = (uint8_t) (DSHOT_FRAME_BITS - 1U - bit);

        for (uint8_t ch = 0; ch < NUM_DSHOT_CHANNELS; ch++) {
            bool bit_set = ((frame[ch] >> shift) & 0x1U) != 0U;
            dshot_burst_buffer[bit][ch] = bit_set ? DSHOT_T1H_TICKS : DSHOT_T0H_TICKS;
        }
    }

    for (uint8_t row = DSHOT_FRAME_BITS; row < DSHOT_BURST_ROWS; row++) {
        for (uint8_t ch = 0; ch < NUM_DSHOT_CHANNELS; ch++) {
            dshot_burst_buffer[row][ch] = 0U;
        }
    }
}

static void dshot_timer_init(void) {
    LL_TIM_SetAutoReload(TIM3, DSHOT_BIT_TICKS - 1U);

    LL_TIM_CC_EnableChannel(TIM3, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH4);

    LL_TIM_ConfigDMABurst(TIM3, LL_TIM_DMABURST_BASEADDR_CCR1, LL_TIM_DMABURST_LENGTH_4TRANSFERS);
}

static void dshot_gpio_init(void) {
    LL_GPIO_SetPinSpeed(DSHOT_GPIO, LL_GPIO_PIN_0, LL_GPIO_SPEED_FREQ_MEDIUM);
    LL_GPIO_SetPinSpeed(DSHOT_GPIO, LL_GPIO_PIN_1, LL_GPIO_SPEED_FREQ_MEDIUM);
    LL_GPIO_SetPinSpeed(DSHOT_GPIO, LL_GPIO_PIN_4, LL_GPIO_SPEED_FREQ_MEDIUM);
    LL_GPIO_SetPinSpeed(DSHOT_GPIO, LL_GPIO_PIN_5, LL_GPIO_SPEED_FREQ_MEDIUM);
}

static void dshot_dma_init(void) {
    LL_DMA_SetPeriphAddress(DSHOT_DMA, DSHOT_DMA_STREAM, (uint32_t) &TIM3->DMAR);
    LL_DMA_SetMemoryAddress(DSHOT_DMA, DSHOT_DMA_STREAM, (uint32_t) dshot_burst_buffer);
}

void dshot_init(void) {
    dshot_gpio_init();
    dshot_dma_init();
    dshot_timer_init();
}

void dshot_set_throttle(dshot_channel_t channel, uint16_t throttle) {
    if (channel >= NUM_DSHOT_CHANNELS) {
        return;
    }

    if ((throttle != 0U) && (throttle < DSHOT_THROTTLE_MIN)) {
        throttle = DSHOT_THROTTLE_MIN;
    }

    if (throttle > DSHOT_THROTTLE_MAX) {
        throttle = DSHOT_THROTTLE_MAX;
    }

    dshot_throttle[channel] = throttle;
}

void dshot_send(void) {
    if (LL_DMA_IsEnabledStream(DSHOT_DMA, DSHOT_DMA_STREAM)) {
        return;
    }

    dshot_fill_burst_buffer();

    LL_TIM_DisableCounter(TIM3);
    LL_TIM_DisableDMAReq_UPDATE(TIM3);

    DMA1->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2
        | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;

    LL_DMA_SetDataLength(DSHOT_DMA, DSHOT_DMA_STREAM, DSHOT_BURST_ROWS * NUM_DSHOT_CHANNELS);
    LL_DMA_EnableStream(DSHOT_DMA, DSHOT_DMA_STREAM);

    LL_TIM_EnableDMAReq_UPDATE(TIM3);
    LL_TIM_GenerateEvent_UPDATE(TIM3);
    LL_TIM_EnableCounter(TIM3);
}
