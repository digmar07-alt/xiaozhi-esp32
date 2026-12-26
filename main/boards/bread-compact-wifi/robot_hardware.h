#pragma once

#include <algorithm>
#include <string>
#include <driver/ledc.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// ================== PINES ==================
#define SERVO_IZQ_GPIO      GPIO_NUM_17
#define SERVO_DER_GPIO      GPIO_NUM_18

#define MOTOR_PWMA_GPIO     GPIO_NUM_38
#define MOTOR_AIN1_GPIO     GPIO_NUM_39
#define MOTOR_AIN2_GPIO     GPIO_NUM_40
#define MOTOR_PWMB_GPIO     GPIO_NUM_8
#define MOTOR_BIN1_GPIO     GPIO_NUM_9
#define MOTOR_BIN2_GPIO     GPIO_NUM_2   // Strapping pin: pull-down obligatorio
#define MOTOR_STBY_GPIO     -1           // -1 = conectado directo a 3.3V

class RobotHardware {
public:
    void Init() {
        InitPwm();
        InitGpio();
        if (MOTOR_STBY_GPIO >= 0) gpio_set_level(MOTOR_STBY_GPIO, 1);
        MoverServos(90, 90); // Brazos en posicion neutra
    }

    // ---------- SERVOS ----------
    void MoverServos(int izq, int der) {
        izq = std::max(0, std::min(180, izq));
        der = std::max(0, std::min(180, der));
        uint32_t duty_izq = 410 + (izq * 1638) / 180;
        uint32_t duty_der = 410 + (der * 1638) / 180;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty_izq);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty_der);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
    }

    // ---------- EXPRESIONES CON BRAZOS ----------
    void Expresion(const std::string& estado) {
        if (estado == "feliz") {
            MoverServos(150, 30);
        } else if (estado == "alerta") {
            MoverServos(170, 170);
        } else if (estado == "saludo") {
            for (int i = 0; i < 2; i++) {
                MoverServos(160, 90); vTaskDelay(pdMS_TO_TICKS(250));
                MoverServos(110, 90); vTaskDelay(pdMS_TO_TICKS(250));
            }
            MoverServos(90, 90);
        } else {
            MoverServos(90, 90);
        }
    }

    // ---------- MOTORES ----------
    void DetenerMotores() {
        gpio_set_level(MOTOR_AIN1_GPIO, 0); gpio_set_level(MOTOR_AIN2_GPIO, 0);
        gpio_set_level(MOTOR_BIN1_GPIO, 0); gpio_set_level(MOTOR_BIN2_GPIO, 0);
        SetMotorPwm(0, 0);
    }

    void MoverMotores(const std::string& dir, int duracion_ms, uint8_t vel = 180) {
        if (dir == "adelante") {
            gpio_set_level(MOTOR_AIN1_GPIO, 1); gpio_set_level(MOTOR_AIN2_GPIO, 0);
            gpio_set_level(MOTOR_BIN1_GPIO, 1); gpio_set_level(MOTOR_BIN2_GPIO, 0);
        } else if (dir == "atras") {
            gpio_set_level(MOTOR_AIN1_GPIO, 0); gpio_set_level(MOTOR_AIN2_GPIO, 1);
            gpio_set_level(MOTOR_BIN1_GPIO, 0); gpio_set_level(MOTOR_BIN2_GPIO, 1);
        } else if (dir == "izquierda") {
            gpio_set_level(MOTOR_AIN1_GPIO, 0); gpio_set_level(MOTOR_AIN2_GPIO, 1);
            gpio_set_level(MOTOR_BIN1_GPIO, 1); gpio_set_level(MOTOR_BIN2_GPIO, 0);
        } else if (dir == "derecha") {
            gpio_set_level(MOTOR_AIN1_GPIO, 1); gpio_set_level(MOTOR_AIN2_GPIO, 0);
            gpio_set_level(MOTOR_BIN1_GPIO, 0); gpio_set_level(MOTOR_BIN2_GPIO, 1);
        } else {
            DetenerMotores();
            return;
        }
        SetMotorPwm(vel, vel);
        vTaskDelay(pdMS_TO_TICKS(duracion_ms));
        DetenerMotores();
    }

private:
    void SetMotorPwm(uint8_t a, uint8_t b) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, a);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, b);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3);
    }

    void InitPwm() {
        // Timer 0: Servos 50Hz, 14 bits
        ledc_timer_config_t t_servo = {};
        t_servo.speed_mode = LEDC_LOW_SPEED_MODE;
        t_servo.duty_resolution = LEDC_TIMER_14_BIT;
        t_servo.timer_num = LEDC_TIMER_0;
        t_servo.freq_hz = 50;
        t_servo.clk_cfg = LEDC_AUTO_CLK;
        ledc_timer_config(&t_servo);

        // Timer 1: Motores 10kHz, 8 bits
        ledc_timer_config_t t_motor = {};
        t_motor.speed_mode = LEDC_LOW_SPEED_MODE;
        t_motor.duty_resolution = LEDC_TIMER_8_BIT;
        t_motor.timer_num = LEDC_TIMER_1;
        t_motor.freq_hz = 10000;
        t_motor.clk_cfg = LEDC_AUTO_CLK;
        ledc_timer_config(&t_motor);

        auto cfg_ch = [](int gpio, ledc_channel_t ch, ledc_timer_t tm) {
            ledc_channel_config_t c = {};
            c.gpio_num = gpio;
            c.speed_mode = LEDC_LOW_SPEED_MODE;
            c.channel = ch;
            c.intr_type = LEDC_INTR_DISABLE;
            c.timer_sel = tm;
            c.duty = 0;
            c.hpoint = 0;
            ledc_channel_config(&c);
        };

        cfg_ch(SERVO_IZQ_GPIO, LEDC_CHANNEL_0, LEDC_TIMER_0);
        cfg_ch(SERVO_DER_GPIO, LEDC_CHANNEL_1, LEDC_TIMER_0);
        cfg_ch(MOTOR_PWMA_GPIO, LEDC_CHANNEL_2, LEDC_TIMER_1);
        cfg_ch(MOTOR_PWMB_GPIO, LEDC_CHANNEL_3, LEDC_TIMER_1);
    }

    void InitGpio() {
        gpio_config_t out_conf = {};
        out_conf.pin_bit_mask =
            (1ULL << MOTOR_AIN1_GPIO) | (1ULL << MOTOR_AIN2_GPIO) |
            (1ULL << MOTOR_BIN1_GPIO) | (1ULL << MOTOR_BIN2_GPIO);
        if (MOTOR_STBY_GPIO >= 0) {
            out_conf.pin_bit_mask |= (1ULL << MOTOR_STBY_GPIO);
        }
        out_conf.mode = GPIO_MODE_OUTPUT;
        gpio_config(&out_conf);

        // Pull-down en GPIO 2 (strapping pin)
        gpio_pullup_dis(MOTOR_BIN2_GPIO);
        gpio_pulldown_en(MOTOR_BIN2_GPIO);
    }
};
