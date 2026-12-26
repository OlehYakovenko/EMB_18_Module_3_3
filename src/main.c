#include <stdint.h>
#include <stdbool.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define POT_ADC_CHANNEL      ADC_CHANNEL_3
#define ADC_MAX_VALUE        4095

#define MOTOR_GPIO           5
#define LED_GPIO             6
#define BUTTON_GPIO          GPIO_NUM_7

#define PWM_FREQUENCY_HZ     1000
#define PWM_RESOLUTION       LEDC_TIMER_8_BIT
#define PWM_MAX_VALUE        255

#define PWM_MODE             LEDC_LOW_SPEED_MODE
#define PWM_TIMER            LEDC_TIMER_0
#define MOTOR_PWM_CHANNEL    LEDC_CHANNEL_0
#define LED_PWM_CHANNEL      LEDC_CHANNEL_1

#define DEBOUNCE_US          50000
#define LOG_INTERVAL_US      250000
#define POLLING_INTERVAL_MS  10

static const char *TAG = "DUAL_PWM";

typedef enum
{
    CONTROL_LED,
    CONTROL_MOTOR
} control_mode_t;

static control_mode_t control_mode = CONTROL_LED;

static adc_oneshot_unit_handle_t adc_handle;

static uint32_t led_duty = 0;
static uint32_t motor_duty = 0;

static int button_last_raw = 1;
static int button_stable = 1;
static int64_t button_changed_at = 0;

static void adc_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1
    };

    ESP_ERROR_CHECK(
        adc_oneshot_new_unit(&unit_config, &adc_handle)
    );

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12
    };

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle,
            POT_ADC_CHANNEL,
            &channel_config
        )
    );
}

static void button_init(void)
{
    gpio_config_t button_config = {
        .pin_bit_mask = (1ULL << BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&button_config));
}

static void pwm_channel_init(
    int gpio,
    ledc_channel_t channel
)
{
    ledc_channel_config_t config = {
        .gpio_num = gpio,
        .speed_mode = PWM_MODE,
        .channel = channel,
        .timer_sel = PWM_TIMER,
        .intr_type = LEDC_INTR_DISABLE,
        .duty = 0,
        .hpoint = 0
    };

    ESP_ERROR_CHECK(ledc_channel_config(&config));
}

static void pwm_init(void)
{
    ledc_timer_config_t timer_config = {
        .speed_mode = PWM_MODE,
        .timer_num = PWM_TIMER,
        .duty_resolution = PWM_RESOLUTION,
        .freq_hz = PWM_FREQUENCY_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };

    ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

    pwm_channel_init(MOTOR_GPIO, MOTOR_PWM_CHANNEL);
    pwm_channel_init(LED_GPIO, LED_PWM_CHANNEL);
}

static void pwm_set_duty(
    ledc_channel_t channel,
    uint32_t duty
)
{
    ESP_ERROR_CHECK(
        ledc_set_duty(PWM_MODE, channel, duty)
    );

    ESP_ERROR_CHECK(
        ledc_update_duty(PWM_MODE, channel)
    );
}

static bool button_pressed(void)
{
    int raw = gpio_get_level(BUTTON_GPIO);
    int64_t now = esp_timer_get_time();

    if (raw != button_last_raw)
    {
        button_last_raw = raw;
        button_changed_at = now;
    }

    if (raw != button_stable &&
        (now - button_changed_at) >= DEBOUNCE_US)
    {
        button_stable = raw;

        return button_stable == 0;
    }

    return false;
}

static unsigned int duty_to_percent(uint32_t duty)
{
    return (duty * 100U + 127U) / PWM_MAX_VALUE;
}

static void toggle_control_mode(void)
{
    if (control_mode == CONTROL_LED)
    {
        control_mode = CONTROL_MOTOR;

        ESP_LOGI(TAG, "Mode switched: MOTOR");
    }
    else
    {
        control_mode = CONTROL_LED;

        ESP_LOGI(TAG, "Mode switched: LED");
    }
}

void app_main(void)
{
    adc_init();
    button_init();
    pwm_init();

    int64_t last_log = 0;

    ESP_LOGI(TAG, "Independent PWM control started");
    ESP_LOGI(TAG, "Motor channel: resistive test load");
    ESP_LOGI(TAG, "Initial mode: LED");

    while (1)
    {
        if (button_pressed())
        {
            toggle_control_mode();
        }

        int raw = 0;

        ESP_ERROR_CHECK(
            adc_oneshot_read(
                adc_handle,
                POT_ADC_CHANNEL,
                &raw
            )
        );

        uint32_t duty =
            (uint32_t)raw * PWM_MAX_VALUE / ADC_MAX_VALUE;

        if (control_mode == CONTROL_LED)
        {
            if (duty != led_duty)
            {
                led_duty = duty;

                pwm_set_duty(
                    LED_PWM_CHANNEL,
                    led_duty
                );
            }
        }
        else
        {
            if (duty != motor_duty)
            {
                motor_duty = duty;

                pwm_set_duty(
                    MOTOR_PWM_CHANNEL,
                    motor_duty
                );
            }
        }

        int64_t now = esp_timer_get_time();

        if (now - last_log >= LOG_INTERVAL_US)
        {
            last_log = now;

            ESP_LOGI(
                TAG,
                "Mode: %s | ADC: %4d | LED: %3u%% | MOTOR: %3u%%",
                control_mode == CONTROL_LED ? "LED" : "MOTOR",
                raw,
                duty_to_percent(led_duty),
                duty_to_percent(motor_duty)
            );
        }

        vTaskDelay(pdMS_TO_TICKS(POLLING_INTERVAL_MS));
    }
}