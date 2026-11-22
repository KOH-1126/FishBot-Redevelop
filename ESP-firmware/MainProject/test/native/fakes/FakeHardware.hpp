#pragma once
#include <cassert>
#include <cstdint>
#include <functional>

namespace Fake {
struct Unit { int count = 0; bool ok = true; };
extern Unit units[2];
extern int duty[2];
extern int attached;
extern int64_t nowUs;
extern std::function<void()> tick;
extern void (*task)(void*);
}
using TickType_t = uint32_t;
using BaseType_t = int;
using portMUX_TYPE = int;
constexpr int portMUX_INITIALIZER_UNLOCKED = 0;
constexpr int pdPASS = 1;
constexpr int ESP_OK = 0;
#define ESP_ERROR_CHECK(result) assert((result) == ESP_OK)
#define configASSERT(result) assert(result)
#define pdMS_TO_TICKS(ms) (ms)
inline void portENTER_CRITICAL(portMUX_TYPE*) {}
inline void portEXIT_CRITICAL(portMUX_TYPE*) {}
inline uint32_t millis() { return static_cast<uint32_t>(Fake::nowUs / 1000); }
inline int64_t esp_timer_get_time() { return Fake::nowUs; }
inline TickType_t xTaskGetTickCount() { return millis(); }
inline void vTaskDelayUntil(TickType_t*, TickType_t period) {
    Fake::tick();
    Fake::nowUs += period * 1000;
}
inline BaseType_t xTaskCreatePinnedToCore(void (*task)(void*), const char*, uint32_t,
                                        void*, int, void*, int) {
    Fake::task = task;
    return pdPASS;
}
template<class T> T constrain(T value, T low, T high) {
    return value < low ? low : (value > high ? high : value);
}
class Esp32McpwmMotor {
public:
    void attachMotor(int, int, int) { ++Fake::attached; }
    void updateMotorSpeed(int wheel, int value) { Fake::duty[wheel] = value; }
};
using pcnt_unit_handle_t = Fake::Unit*;
using pcnt_channel_handle_t = int;
struct pcnt_unit_config_t {
    int low_limit, high_limit;
    struct { bool accum_count; } flags;
};
struct pcnt_glitch_filter_config_t { int max_glitch_ns; };
struct pcnt_chan_config_t { int edge_gpio_num, level_gpio_num; };
constexpr int PCNT_CHANNEL_EDGE_ACTION_DECREASE = 0;
constexpr int PCNT_CHANNEL_EDGE_ACTION_INCREASE = 1;
constexpr int PCNT_CHANNEL_LEVEL_ACTION_KEEP = 0;
constexpr int PCNT_CHANNEL_LEVEL_ACTION_INVERSE = 1;
inline int pcnt_new_unit(pcnt_unit_config_t*, pcnt_unit_handle_t* handle) {
    static int next = 0;
    *handle = &Fake::units[next++];
    return ESP_OK;
}
inline int pcnt_new_channel(pcnt_unit_handle_t, pcnt_chan_config_t*, pcnt_channel_handle_t* out) {
    *out = 0;
    return ESP_OK;
}
inline int pcnt_unit_set_glitch_filter(pcnt_unit_handle_t, pcnt_glitch_filter_config_t*) { return ESP_OK; }
inline int pcnt_channel_set_edge_action(pcnt_channel_handle_t, int, int) { return ESP_OK; }
inline int pcnt_channel_set_level_action(pcnt_channel_handle_t, int, int) { return ESP_OK; }
inline int pcnt_unit_add_watch_point(pcnt_unit_handle_t, int) { return ESP_OK; }
inline int pcnt_unit_enable(pcnt_unit_handle_t) { return ESP_OK; }
inline int pcnt_unit_clear_count(pcnt_unit_handle_t unit) { unit->count = 0; return ESP_OK; }
inline int pcnt_unit_start(pcnt_unit_handle_t) { return ESP_OK; }
inline int pcnt_unit_get_count(pcnt_unit_handle_t unit, int* out) {
    if (!unit->ok) return -1;
    *out = unit->count;
    return ESP_OK;
}
