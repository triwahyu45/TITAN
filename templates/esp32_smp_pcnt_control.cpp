// ESP-IDF 5.x, dual-core ESP32. Add this file to the main component's SRCS.
// Use REQUIRES driver on early 5.x; on 5.3+ use esp_driver_pcnt esp_driver_gpio.
// Choose encoder pins and filter for the board and minimum pulse width.
#include <cinttypes>
#include <cstdint>

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc_caps.h"

#if CONFIG_FREERTOS_UNICORE
#error Select a dual-core FreeRTOS build
#endif

namespace {
constexpr int kProCpu = 0;
constexpr int kAppCpu = 1;
constexpr gpio_num_t kEncoderA = GPIO_NUM_32;
constexpr gpio_num_t kEncoderB = GPIO_NUM_33;
constexpr int kHighLimit = 30000;
constexpr int kLowLimit = -30000;
constexpr TickType_t kControlPeriod = pdMS_TO_TICKS(10);
constexpr TickType_t kTelemetryPeriod = pdMS_TO_TICKS(100);
constexpr TickType_t kCommandTimeout = pdMS_TO_TICKS(250);
constexpr uint32_t kControlStackBytes = 4096;
constexpr uint32_t kCommsStackBytes = 4096;
constexpr char kTag[] = "smp_pcnt";
constexpr bool kEnableWakeGpio = false;
constexpr gpio_num_t kWakeGpio = GPIO_NUM_27;

static_assert(SOC_CPU_CORES_NUM > 1, "Select a dual-core ESP32");
static_assert(kControlPeriod > 0, "Increase CONFIG_FREERTOS_HZ");
static_assert(sizeof(TickType_t) == sizeof(uint32_t), "Requires 32-bit ticks");
static_assert(sizeof(int) == sizeof(int32_t), "PCNT returns a 32-bit int");

struct Command {
    int32_t counts_per_period;
    uint32_t received_tick;
    bool valid;
};

struct Telemetry {
    int64_t position;
    int32_t delta;
    int32_t output;
    uint32_t overruns;
};

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
Command latest_command{};
Telemetry latest_telemetry{};
pcnt_unit_handle_t encoder = nullptr;

constexpr bool elapsed(uint32_t now, uint32_t last, uint32_t period)
{
    return static_cast<uint32_t>(now - last) >= period;
}

int32_t count_delta(uint32_t now, uint32_t last)
{
    // Sample faster than half the 32-bit range in either direction. Widen
    // before subtracting the modulus to avoid signed overflow on rollover.
    const uint32_t delta = now - last;
    const int64_t signed_delta = delta <= INT32_MAX ? delta : int64_t{delta} - (int64_t{1} << 32);
    return static_cast<int32_t>(signed_delta);
}

void init_encoder()
{
    pcnt_unit_config_t unit{};
    unit.high_limit = kHighLimit;
    unit.low_limit = kLowLimit;
    unit.flags.accum_count = true;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit, &encoder));

    pcnt_glitch_filter_config_t filter{};
    filter.max_glitch_ns = 1000;
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(encoder, &filter));

    pcnt_chan_config_t config_a{};
    config_a.edge_gpio_num = kEncoderA;
    config_a.level_gpio_num = kEncoderB;
    pcnt_chan_config_t config_b{};
    config_b.edge_gpio_num = kEncoderB;
    config_b.level_gpio_num = kEncoderA;
    pcnt_channel_handle_t a = nullptr;
    pcnt_channel_handle_t b = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(encoder, &config_a, &a));
    ESP_ERROR_CHECK(pcnt_new_channel(encoder, &config_b, &b));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(a, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                                PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(b, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(a, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                 PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(b, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                 PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    // Both limits enable driver compensation. Counts between limit events
    // must leave the PCNT ISR time to run. Enable CONFIG_PCNT_ISR_IRAM_SAFE
    // if counts must stay accurate through flash/cache stalls.
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder, kHighLimit));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder, kLowLimit));
    ESP_ERROR_CHECK(pcnt_unit_enable(encoder));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(encoder)); // Arms the watch points.
    ESP_ERROR_CHECK(pcnt_unit_start(encoder));
}

// With ESP_INTR_FLAG_IRAM, every reachable instruction (including the
// FreeRTOS notification/yield path) must be in IRAM or ROM, and accessed
// data must be in internal DRAM. Check the SDK config and linker map.
void IRAM_ATTR wake_comms_isr(void *context)
{
    BaseType_t woken = pdFALSE;
    xTaskNotifyFromISR(static_cast<TaskHandle_t>(context), 1u, eSetBits, &woken);
    if (woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

bool try_read_command(int32_t &counts_per_period)
{
    // Replace with one bounded, non-blocking read of a validated command.
    (void)counts_per_period;
    return false;
}

void comms_task(void *)
{
    uint32_t last_report = xTaskGetTickCount();
    for (;;) {
        xTaskNotifyWait(0, UINT32_MAX, nullptr, kTelemetryPeriod);
        const uint32_t now = xTaskGetTickCount();
        int32_t target = 0;
        if (try_read_command(target)) {
            portENTER_CRITICAL(&mux);
            latest_command = {target, now, true};
            portEXIT_CRITICAL(&mux);
        }
        if (elapsed(now, last_report, kTelemetryPeriod)) {
            last_report = now;
            portENTER_CRITICAL(&mux);
            const Telemetry sample = latest_telemetry;
            portEXIT_CRITICAL(&mux);
            ESP_LOGI(kTag, "position=%" PRId64 " delta=%" PRId32 " output=%" PRId32
                     " overruns=%" PRIu32, sample.position, sample.delta, sample.output,
                     sample.overruns);
        }
    }
}

void control_task(void *)
{
    int count = 0;
    // The SDK accumulator is a signed int. For deployments that can exceed
    // its range, rebase while the encoder is stationary or validate wrapping
    // behavior of the chosen SDK build. Differences below are unsigned.
    ESP_ERROR_CHECK(pcnt_unit_get_count(encoder, &count));
    uint32_t previous = static_cast<uint32_t>(count);
    int64_t position = count;
    uint32_t overruns = 0;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        if (xTaskDelayUntil(&last_wake, kControlPeriod) == pdFALSE) {
            ++overruns;
            // Skip catch-up cycles so both idle tasks can feed the TWDT.
            last_wake = xTaskGetTickCount();
            continue;
        }
        portENTER_CRITICAL(&mux);
        const Command command = latest_command;
        portEXIT_CRITICAL(&mux);
        const uint32_t now = xTaskGetTickCount();

        ESP_ERROR_CHECK(pcnt_unit_get_count(encoder, &count));
        const uint32_t current = static_cast<uint32_t>(count);
        const int32_t delta = count_delta(current, previous);
        previous = current;
        position += delta;

        int32_t output = 0;
        if (command.valid && !elapsed(now, command.received_tick, kCommandTimeout)) {
            const int64_t error = int64_t{command.counts_per_period} - delta;
            constexpr int32_t kOutputLimit = 100;
            if (error > kOutputLimit) {
                output = kOutputLimit;
            } else if (error < -kOutputLimit) {
                output = -kOutputLimit;
            } else {
                output = static_cast<int32_t>(error);
            }
        }
        // Apply the bounded output here using a bounded, non-blocking driver.
        portENTER_CRITICAL(&mux);
        latest_telemetry = {position, delta, output, overruns};
        portEXIT_CRITICAL(&mux);
    }
}
} // namespace

extern "C" void app_main(void)
{
    init_encoder();
    TaskHandle_t comms = nullptr;
    // ESP-IDF xTaskCreatePinnedToCore stack depth is in bytes.
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(comms_task, "comms", kCommsStackBytes, nullptr,
                                            2, &comms, kProCpu) == pdPASS ? ESP_OK : ESP_FAIL);
    if (kEnableWakeGpio) {
        gpio_config_t config{};
        config.pin_bit_mask = uint64_t{1} << kWakeGpio;
        config.mode = GPIO_MODE_INPUT;
        config.pull_up_en = GPIO_PULLUP_ENABLE;
        config.intr_type = GPIO_INTR_NEGEDGE;
        ESP_ERROR_CHECK(gpio_config(&config));
        ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_IRAM));
        ESP_ERROR_CHECK(gpio_isr_handler_add(kWakeGpio, wake_comms_isr, comms));
    }
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(control_task, "control", kControlStackBytes, nullptr,
                                            5, nullptr, kAppCpu) == pdPASS ? ESP_OK : ESP_FAIL);
}
