#include <stdio.h>
#include <math.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/ledc.h"

#include "esp_log.h"

// ================= CONFIG HARDWARE CHAUFFE ET POMPE =================

// GPIO
static const gpio_num_t PUMP_PIN   = GPIO_NUM_17;
static const gpio_num_t HEATER_PIN = GPIO_NUM_16;

// ================= LEDC (PWM pour ESP32-S3) =================

static const ledc_mode_t     LEDC_MODE     = LEDC_LOW_SPEED_MODE;
static const ledc_timer_t   LEDC_TIMER    = LEDC_TIMER_0;
static const ledc_channel_t LEDC_CHANNEL  = LEDC_CHANNEL_0;

static const uint32_t LEDC_FREQUENCY = 1000;               // 1 kHz
static const ledc_timer_bit_t LEDC_RESOLUTION = LEDC_TIMER_8_BIT;

// ================= PID =================

double tempInput    = 25.0;
double tempSetpoint = 65.0;
double tempOutput   = 0.0;

double Kp = 2.0, Ki = 0.5, Kd = 1.0;
double integral = 0.0, last_error = 0.0;

// ================= PROTOTYPES =================

double PID_Compute(double input, double setpoint);
double Temp_Read(void);

// ================= TASK TEMP + PID =================

void TempTask(void *pvParameters)
{
    while (1)
    {
        tempInput  = Temp_Read();
        tempOutput = PID_Compute(tempInput, tempSetpoint);

        uint32_t pwm_value = (uint32_t)fmin(fmax(tempOutput, 0.0), 255.0);

        ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, pwm_value);
        ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// ================= TASK PUMP =================

void PumpTask(void *pvParameters)
{
    while (1)
    {
        gpio_set_level(PUMP_PIN,(tempInput < (tempSetpoint - 2)) ? 1 : 0 );

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// ================= TASK DISPLAY =================

void DisplayTask(void *pvParameters)
{
    while (1)
    {
        printf("Temp: %.2f °C | PWM: %.0f | Pump: %s\n",tempInput,tempOutput, gpio_get_level(PUMP_PIN) ? "ON" : "OFF");

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// ================= PID =================

double PID_Compute(double input, double setpoint)
{
    double error = setpoint - input;
    integral += error;
    double derivative = error - last_error;
    last_error = error;

    return (Kp * error) + (Ki * integral) + (Kd * derivative);
}

// =================Temperature Read (SIMU) =================

double Temp_Read(void)
{
    static double t = 25.0;
    t += ((rand() % 100) / 500.0) - 0.1;
    return t;
}

// ================= MAIN =================

void setup()
{
    // GPIO initialisation et type IO
    gpio_reset_pin(PUMP_PIN);
    gpio_set_direction(PUMP_PIN, GPIO_MODE_OUTPUT);

    gpio_reset_pin(HEATER_PIN);
    gpio_set_direction(HEATER_PIN, GPIO_MODE_OUTPUT);

    // LEDC TIMER
    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode      = LEDC_MODE;
    timer_cfg.timer_num       = LEDC_TIMER;
    timer_cfg.freq_hz         = LEDC_FREQUENCY;
    timer_cfg.duty_resolution = LEDC_RESOLUTION;
    timer_cfg.clk_cfg         = LEDC_AUTO_CLK;
    ledc_timer_config(&timer_cfg);

    // LEDC CHANNEL
    ledc_channel_config_t channel_cfg = {};
    channel_cfg.speed_mode = LEDC_MODE;
    channel_cfg.channel    = LEDC_CHANNEL;
    channel_cfg.timer_sel  = LEDC_TIMER;
    channel_cfg.intr_type  = LEDC_INTR_DISABLE;
    channel_cfg.gpio_num   = HEATER_PIN;
    channel_cfg.duty       = 0;
    channel_cfg.hpoint     = 0;
    ledc_channel_config(&channel_cfg);

    // TASKS
    xTaskCreate(TempTask, "TempTask", 2048, NULL, 2, NULL);
    xTaskCreate(PumpTask, "PumpTask", 1024, NULL, 1, NULL);
    xTaskCreate(DisplayTask, "DisplayTask", 1024, NULL, 1, NULL);
}

void loop()
{
    // Obligatoire pour Arduino
    // Mais inutilisé car FreeRTOS gère tout
    vTaskDelay(portMAX_DELAY);
}
