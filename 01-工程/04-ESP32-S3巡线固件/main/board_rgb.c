#include "board.h"

#include "driver/rmt_tx.h"

static esp_err_t clear_rgb_on_pin(int pin)
{
    enum { COLOR_BITS = 32, RESET_TICKS = 3000 };
    const rmt_symbol_word_t zero_bit = {
        .level0 = 1, .duration0 = 3,
        .level1 = 0, .duration1 = 9,
    };
    const rmt_symbol_word_t reset = {
        .level0 = 0, .duration0 = RESET_TICKS,
        .level1 = 0, .duration1 = 1,
    };
    /* Allow both 24-bit RGB and 32-bit RGBW chips to receive a full black frame. */
    rmt_symbol_word_t frame[COLOR_BITS + 2];
    frame[0] = frame[COLOR_BITS + 1] = reset;
    for (unsigned i = 1; i <= COLOR_BITS; ++i) {
        frame[i] = zero_bit;
    }

    const rmt_tx_channel_config_t channel_config = {
        .gpio_num = pin,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10000000,
        .mem_block_symbols = 48,
        .trans_queue_depth = 1,
    };
    rmt_channel_handle_t channel;
    esp_err_t result = rmt_new_tx_channel(&channel_config, &channel);
    if (result != ESP_OK) {
        return result;
    }

    const rmt_copy_encoder_config_t encoder_config = {};
    rmt_encoder_handle_t encoder;
    result = rmt_new_copy_encoder(&encoder_config, &encoder);
    if (result == ESP_OK) {
        result = rmt_enable(channel);
        if (result == ESP_OK) {
            const rmt_transmit_config_t tx = {.flags.eot_level = 0};
            result = rmt_transmit(channel, encoder, frame, sizeof(frame), &tx);
            if (result == ESP_OK) {
                result = rmt_tx_wait_all_done(channel, 30);
            }
            rmt_disable(channel);
        }
        rmt_del_encoder(encoder);
    }
    rmt_del_channel(channel);
    return result;
}

esp_err_t board_rgb_off(void)
{
    /* These two GPIOs are reserved for the addressable LED on DevKitC-style boards. */
    const esp_err_t older = clear_rgb_on_pin(48);
    const esp_err_t newer = clear_rgb_on_pin(38);
    return older == ESP_OK ? newer : older;
}
