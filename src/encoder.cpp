#include "encoder.h"
#include <driver/gpio.h>

// Hardware counter range; accum_count extends it in software at every overflow.
static constexpr int COUNT_LIMIT = 30000;
// Pulses shorter than this are ignored. Real encoder pulses last milliseconds; the hardware
// filter tops out at 1023 APB cycles (~12.8 us).
static constexpr uint32_t GLITCH_NS = 10000;

bool QuadEncoder::begin(int pinA, int pinB) {
    if(unit) end();

    pcnt_unit_config_t unitCfg = {};
    unitCfg.low_limit = -COUNT_LIMIT;
    unitCfg.high_limit = COUNT_LIMIT;
    unitCfg.flags.accum_count = 1;
    if(pcnt_new_unit(&unitCfg, &unit) != ESP_OK) { unit = nullptr; return false; }

    pcnt_glitch_filter_config_t filterCfg = {};
    filterCfg.max_glitch_ns = GLITCH_NS;
    pcnt_unit_set_glitch_filter(unit, &filterCfg);

    pcnt_chan_config_t aCfg = {};
    aCfg.edge_gpio_num = pinA;
    aCfg.level_gpio_num = pinB;
    pcnt_chan_config_t bCfg = {};
    bCfg.edge_gpio_num = pinB;
    bCfg.level_gpio_num = pinA;
    if(pcnt_new_channel(unit, &aCfg, &chanA) != ESP_OK ||
       pcnt_new_channel(unit, &bCfg, &chanB) != ESP_OK) {
        end();
        return false;
    }

    // Same sense as ESP32Encoder::attachFullQuad:
    // A edge: rising = down, falling = up; inverted while B is high.
    // B edge: rising = down, falling = up; inverted while A is low.
    pcnt_channel_set_edge_action(chanA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(chanA, PCNT_CHANNEL_LEVEL_ACTION_INVERSE, PCNT_CHANNEL_LEVEL_ACTION_KEEP);
    pcnt_channel_set_edge_action(chanB, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(chanB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    // accum_count needs the limits as watch points to catch the overflows
    pcnt_unit_add_watch_point(unit, COUNT_LIMIT);
    pcnt_unit_add_watch_point(unit, -COUNT_LIMIT);

    // External pull-ups on every board: no internal pulls (some IDF versions enable a pull-up)
    gpio_pullup_dis((gpio_num_t)pinA);
    gpio_pulldown_dis((gpio_num_t)pinA);
    gpio_pullup_dis((gpio_num_t)pinB);
    gpio_pulldown_dis((gpio_num_t)pinB);

    pcnt_unit_enable(unit);
    pcnt_unit_clear_count(unit);
    pcnt_unit_start(unit);
    running = true;
    return true;
}

void QuadEncoder::end() {
    if(!unit) return;
    if(running) {
        pcnt_unit_stop(unit);
        pcnt_unit_disable(unit);
        running = false;
    }
    if(chanA) pcnt_del_channel(chanA);
    if(chanB) pcnt_del_channel(chanB);
    pcnt_del_unit(unit);
    chanA = chanB = nullptr;
    unit = nullptr;
}

int32_t QuadEncoder::count() const {
    int value = 0;
    if(unit) pcnt_unit_get_count(unit, &value);
    return value;
}

void QuadEncoder::clear() {
    if(unit) pcnt_unit_clear_count(unit);
}
