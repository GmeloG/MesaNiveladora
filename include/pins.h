#pragma once
#include <Arduino.h>

// =====================================================================
//  Mapa de pinos - NUCLEO-F767ZI (conector Arduino)
// =====================================================================

// --- Servos MG996R (ambos no TIM4, PWM 50 Hz) ---
#define SERVO_ROLL_PIN PD15  // D9  - TIM4_CH4
#define SERVO_PITCH_PIN PD14 // D10 - TIM4_CH3

// --- Módulo Bluetooth (USART6) ---
#define BT_RX_PIN PG9  // D0  <- TXD do módulo
#define BT_TX_PIN PG14 // D1  -> RXD do módulo
#define BT_BAUD 9600   // default habitual destes módulos

// --- IMU MPU6050 (I2C1) ---
#define IMU_SDA_PIN PB9 // D14
#define IMU_SCL_PIN PB8 // D15

// --- LEDs de estado externos (conector CN10) ---
// Cada LED: pino -> resistência 220-330 ohm -> LED -> GND
#define LED_GREEN_PIN PE9       // D6
#define LED_RED_PIN PE11        // D5
#define LED_BLUE_PIN PF13       // D7
#define STATUS_LED_ACTIVE_LOW 0 // 1 se for LED bicolor de ânodo comum (comum ao 3V3)

// --- Relé de corte da alimentação dos servos (módulo KY-019, conector CN9) ---
// S -> A1, + -> 5V, - -> GND. Contacto: +5 V da fonte -> COM, NO -> V+ dos servos
#define RELAY_PIN PC0           // A1
#define RELAY_ACTIVE_HIGH 1     // 1: relé fecha com nível alto

// --- Parâmetros dos servos ---
#define SERVO_PERIOD_US 20000 // 50 Hz
// Curso completo do MG996R: 500-2500 us ~ 0-180 graus reais
// (assim os "graus" do código são aproximadamente graus reais do servo)
#define SERVO_PULSE_MIN_US 500
#define SERVO_PULSE_MAX_US 2500
#define SERVO_RAW_MIN_US 500 // limites absolutos para o comando de calibração
#define SERVO_RAW_MAX_US 2500
