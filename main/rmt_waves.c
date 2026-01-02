#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_cpu.h"
#include "driver/gpio.h"
#include "soc/gpio_struct.h"
#include "esp_log.h"

static const char *TAG = "CRT_DEDICATED";

#define PIN_X_AXIS      25
#define PIN_Y_AXIS      26
#define PIN_BLANKING    27

#define SAMPLE_RATE_HZ  500000
#define SAMPLES_PER_PERIOD 16
#define CPU_FREQ_MHZ 240

// Pre-computed GPIO patterns
static uint32_t gpio_buffer[SAMPLES_PER_PERIOD] __attribute__((aligned(4)));
static volatile bool core1_running = false;

void generate_waveforms(void)
{
    ESP_LOGI(TAG, "Generating waveform buffer...");
    
    memset(gpio_buffer, 0, sizeof(gpio_buffer));
    
    for (int i = 0; i < SAMPLES_PER_PERIOD; i++) {
        uint32_t pattern = 0;
        
        // X-axis: HIGH first half (0-7), LOW second half (8-15)
        if (i < SAMPLES_PER_PERIOD / 2) {
            pattern |= (1 << PIN_X_AXIS);
        }
        
        // Y-axis: 90° lag = 1/4 period = 4 samples delay
        if (i >= SAMPLES_PER_PERIOD / 4 && i < 3 * SAMPLES_PER_PERIOD / 4) {
            pattern |= (1 << PIN_Y_AXIS);
        }
        
        // Blanking: Toggle every sample
        if (i % 2 == 0) {
            pattern |= (1 << PIN_BLANKING);
        }
        
        gpio_buffer[i] = pattern;
    }
    
    ESP_LOGI(TAG, "Waveform buffer (B:Y:X):");
    for (int i = 0; i < SAMPLES_PER_PERIOD; i++) {
        uint8_t x = (gpio_buffer[i] >> PIN_X_AXIS) & 1;
        uint8_t y = (gpio_buffer[i] >> PIN_Y_AXIS) & 1;
        uint8_t b = (gpio_buffer[i] >> PIN_BLANKING) & 1;
        ESP_LOGI(TAG, "  [%2d]: %d%d%d", i, b, y, x);
    }
}

// Core 1 task - tight loop WITHOUT disabling interrupts
void IRAM_ATTR core1_task(void *arg)
{
    ESP_LOGI(TAG, "Core 1 task starting (interrupts ENABLED)");
    
    uint32_t idx = 0;
    const uint32_t gpio_mask = (1 << PIN_X_AXIS) | (1 << PIN_Y_AXIS) | (1 << PIN_BLANKING);
    
    // Calculate based on configured CPU frequency
    const uint32_t cycles_per_sample = (CPU_FREQ_MHZ * 1000000) / SAMPLE_RATE_HZ;
    
    ESP_LOGI(TAG, "Cycles per sample: %lu (assuming CPU @ %d MHz)", cycles_per_sample, CPU_FREQ_MHZ);
    
    core1_running = true;
    
    uint32_t next_time = esp_cpu_get_cycle_count() + cycles_per_sample;
    
    // Tight loop - interrupts stay enabled
    while (1) {
        // Wait for next sample time
        uint32_t now;
        while ((now = esp_cpu_get_cycle_count()) < next_time) {
            // Busy wait
        }
        
        // Update GPIO
        uint32_t pattern = gpio_buffer[idx];
        GPIO.out = (GPIO.out & ~gpio_mask) | pattern;
        
        // Advance to next sample
        idx = (idx + 1) % SAMPLES_PER_PERIOD;
        next_time += cycles_per_sample;
        
        // Handle wraparound
        if (now > next_time) {
            next_time = now + cycles_per_sample;
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "CRT Vector Display - Dedicated Core (Interrupts Enabled)");
    ESP_LOGI(TAG, "Check boot log for actual CPU frequency");
    
    // Configure GPIOs
    gpio_config_t io_conf = {
        .pin_bit_mask = ((1ULL << PIN_X_AXIS) | (1ULL << PIN_Y_AXIS) | (1ULL << PIN_BLANKING)),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    
    // Generate waveforms
    generate_waveforms();
    
    ESP_LOGI(TAG, "Target: %d Hz sample rate", SAMPLE_RATE_HZ);
    ESP_LOGI(TAG, "Output: %d Hz (31.25 kHz)", SAMPLE_RATE_HZ / SAMPLES_PER_PERIOD);
    
    // Create task pinned to Core 1 with MAXIMUM priority
    xTaskCreatePinnedToCore(
        core1_task,
        "core1_bitbang",
        4096,
        NULL,
        configMAX_PRIORITIES - 1,
        NULL,
        1  // Pin to Core 1
    );
    
    // Wait for Core 1 to start
    while (!core1_running) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    
    ESP_LOGI(TAG, "=== Signals running on Core 1 ===");
    ESP_LOGI(TAG, "  X-axis: GPIO%d @ 31.25 kHz (0°)", PIN_X_AXIS);
    ESP_LOGI(TAG, "  Y-axis: GPIO%d @ 31.25 kHz (90°)", PIN_Y_AXIS);
    ESP_LOGI(TAG, "  Blanking: GPIO%d @ 250 kHz", PIN_BLANKING);
    ESP_LOGI(TAG, "  Phase-locked and stable!");
    
    // Core 0 for your application
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}