#include "bsp_ws2812.h"

#include <stdbool.h>
#include <stddef.h>

#include "driver/rmt_tx.h"

#define BSP_WS2812_RESOLUTION_HZ  10000000U
#define BSP_WS2812_MEM_SYMBOLS    64U
#define BSP_WS2812_QUEUE_DEPTH    1U
#define BSP_WS2812_RESET_US       50U
#define BSP_WS2812_BITS_PER_BYTE  8U

static rmt_channel_handle_t ws2812_channel;
static rmt_encoder_handle_t ws2812_encoder;
static uint8_t ws2812_initialized;

static const rmt_symbol_word_t ws2812_zero = {
    .level0 = 1,
    .duration0 = 3U, /* T0H = 0.3 us */
    .level1 = 0,
    .duration1 = 9U, /* T0L = 0.9 us */
};

static const rmt_symbol_word_t ws2812_one = {
    .level0 = 1,
    .duration0 = 9U, /* T1H = 0.9 us */
    .level1 = 0,
    .duration1 = 3U, /* T1L = 0.3 us */
};

static const rmt_symbol_word_t ws2812_reset = {
    .level0 = 0,
    .duration0 = BSP_WS2812_RESOLUTION_HZ / 1000000U * BSP_WS2812_RESET_US / 2U,
    .level1 = 0,
    .duration1 = BSP_WS2812_RESOLUTION_HZ / 1000000U * BSP_WS2812_RESET_US / 2U,
};

static size_t BSP_WS2812_Encode(const void *data, size_t data_size,
                                size_t symbols_written, size_t symbols_free,
                                rmt_symbol_word_t *symbols, bool *done,
                                void *arg)
{
    const uint8_t *bytes = (const uint8_t *)data;
    size_t data_pos = symbols_written / BSP_WS2812_BITS_PER_BYTE;

    (void)arg;
    if (data_pos < data_size) {
        size_t symbol_pos = 0U;

        if (symbols_free < BSP_WS2812_BITS_PER_BYTE) {
            return 0U;
        }
        for (uint8_t mask = 0x80U; mask != 0U; mask >>= 1U) {
            symbols[symbol_pos++] = (bytes[data_pos] & mask) != 0U
                                        ? ws2812_one : ws2812_zero;
        }
        return symbol_pos;
    }

    if (symbols_free == 0U) {
        return 0U;
    }
    symbols[0] = ws2812_reset;
    *done = true;
    return 1U;
}

BSP_StatusTypeDef BSP_WS2812_Init(void)
{
    if (ws2812_initialized != 0U) {
        return BSP_OK;
    }

    const rmt_tx_channel_config_t channel_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = BSP_WS2812_GPIO_NUM,
        .mem_block_symbols = BSP_WS2812_MEM_SYMBOLS,
        .resolution_hz = BSP_WS2812_RESOLUTION_HZ,
        .trans_queue_depth = BSP_WS2812_QUEUE_DEPTH,
    };
    const rmt_simple_encoder_config_t encoder_config = {
        .callback = BSP_WS2812_Encode,
        .min_chunk_size = BSP_WS2812_BITS_PER_BYTE,
    };

    if (rmt_new_tx_channel(&channel_config, &ws2812_channel) != ESP_OK) {
        return BSP_ERROR;
    }
    if (rmt_new_simple_encoder(&encoder_config, &ws2812_encoder) != ESP_OK) {
        (void)rmt_del_channel(ws2812_channel);
        ws2812_channel = NULL;
        return BSP_ERROR;
    }
    if (rmt_enable(ws2812_channel) != ESP_OK) {
        (void)rmt_del_encoder(ws2812_encoder);
        (void)rmt_del_channel(ws2812_channel);
        ws2812_encoder = NULL;
        ws2812_channel = NULL;
        return BSP_ERROR;
    }

    ws2812_initialized = 1U;
    if (BSP_WS2812_Clear() != BSP_OK) {
        BSP_WS2812_DeInit();
        return BSP_ERROR;
    }
    return BSP_OK;
}

BSP_StatusTypeDef BSP_WS2812_SetColor(uint8_t red, uint8_t green, uint8_t blue)
{
    const uint8_t pixel_grb[3] = {green, red, blue};
    const rmt_transmit_config_t transmit_config = {
        .loop_count = 0,
    };

    if (ws2812_initialized == 0U) {
        return BSP_ERROR;
    }
    if (rmt_transmit(ws2812_channel, ws2812_encoder, pixel_grb,
                     sizeof(pixel_grb), &transmit_config) != ESP_OK) {
        return BSP_BUSY;
    }
    if (rmt_tx_wait_all_done(ws2812_channel, -1) != ESP_OK) {
        return BSP_ERROR;
    }
    return BSP_OK;
}

BSP_StatusTypeDef BSP_WS2812_Clear(void)
{
    return BSP_WS2812_SetColor(0U, 0U, 0U);
}

void BSP_WS2812_DeInit(void)
{
    if (ws2812_initialized == 0U) {
        return;
    }
    (void)rmt_disable(ws2812_channel);
    (void)rmt_del_encoder(ws2812_encoder);
    (void)rmt_del_channel(ws2812_channel);
    ws2812_encoder = NULL;
    ws2812_channel = NULL;
    ws2812_initialized = 0U;
}
