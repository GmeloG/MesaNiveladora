#pragma once
// LED de estado RGB (pernas R, G e B, cada uma com a sua resistência).
//
//   Azul a piscar        OFF, à espera do telemóvel (pronto para emparelhar)
//   Vermelho fixo        OFF, telemóvel ligado
//   Vermelho a piscar    erro: IMU em falha ou corte de segurança (5 s)
//   Verde fixo           NIVELAR a controlar
//   Amarelo fixo         SEGUIR a receber o telemóvel
//   Amarelo a piscar     SEGUIR à espera de dados do telemóvel
//   Ciano (verde+azul)   MANUAL
//   Branco               a calibrar o giroscópio

#include <Arduino.h>
#include "pins.h"

enum class LedState : uint8_t { IDLE, PAIRING, ERROR, MANUAL, LEVEL, FOLLOW, WAITING, CALIB };

class StatusLed {
public:
  void begin() {
    pinMode(LED_GREEN_PIN, OUTPUT);
    pinMode(LED_RED_PIN, OUTPUT);
    pinMode(LED_BLUE_PIN, OUTPUT);
    set(false, false, false);
  }

  void set(bool r, bool g, bool b) {
    write(LED_RED_PIN, r);
    write(LED_GREEN_PIN, g);
    write(LED_BLUE_PIN, b);
  }

  void update(LedState s) {
    uint32_t t = millis();
    bool fast = (t / 125) % 2;   // 4 Hz
    bool slow = (t / 500) % 2;   // 1 Hz
    switch (s) {
      case LedState::IDLE:    set(true,  false, false); break;   // vermelho
      case LedState::PAIRING: set(false, false, slow);  break;   // azul a piscar
      case LedState::ERROR:   set(fast,  false, false); break;   // vermelho a piscar
      case LedState::MANUAL:  set(false, true,  true);  break;   // ciano
      case LedState::LEVEL:   set(false, true,  false); break;   // verde
      case LedState::FOLLOW:  set(true,  true,  false); break;   // amarelo
      case LedState::WAITING: set(slow,  slow,  false); break;   // amarelo a piscar
      case LedState::CALIB:   set(true,  true,  true);  break;   // branco
    }
  }

private:
  static void write(uint32_t pin, bool on) {
#if STATUS_LED_ACTIVE_LOW
    digitalWrite(pin, on ? LOW : HIGH);    // LED RGB de ânodo comum
#else
    digitalWrite(pin, on ? HIGH : LOW);    // LED RGB de cátodo comum
#endif
  }
};
