#ifndef ALARM_SYSTEM_H
#define ALARM_SYSTEM_H

#include "CoreTypes.h"

class AlarmSystem : public HardwareModule {
  private:
    const uint8_t _buzzer1, _buzzer2, _led1, _led2;
    bool     _leftLedState;
    uint8_t  _ledCounter;
    uint32_t _lastBlinkMs;

    void playSmoothStep(uint16_t hp, uint8_t cycles, uint8_t ledRate) {
      for (uint8_t c = 0; c < cycles; c++) {
        PORTD |=  (1 << PD2);
        PORTB |=  (1 << PB3);
        delayMicroseconds(hp);

        PORTD &= ~(1 << PD2);
        PORTB &= ~(1 << PB3);
        delayMicroseconds(hp);
      }

      if (++_ledCounter >= ledRate) {
        _ledCounter   = 0;
        _leftLedState = !_leftLedState;
        digitalWrite(_led1, _leftLedState ? HIGH : LOW);
        digitalWrite(_led2, _leftLedState ? LOW  : HIGH);
      }
    }

  public:
    AlarmSystem(uint8_t b1, uint8_t b2, uint8_t l1, uint8_t l2)
      : _buzzer1(b1), _buzzer2(b2), _led1(l1), _led2(l2),
        _leftLedState(true), _ledCounter(0), _lastBlinkMs(0) {}

    void begin() override {
      pinMode(_buzzer1, OUTPUT); pinMode(_buzzer2, OUTPUT);
      pinMode(_led1, OUTPUT);    pinMode(_led2, OUTPUT);
      silence();
    }

    void silence() {
      digitalWrite(_buzzer1, LOW); digitalWrite(_buzzer2, LOW);
      digitalWrite(_led1, LOW);    digitalWrite(_led2, LOW);
    }

    void startupReady() {
      for (uint8_t i = 0; i < 2; i++) {
        digitalWrite(_led1, HIGH); digitalWrite(_led2, HIGH);
        playSmoothStep(400, 65, 100);
        silence();
        delay(90);
      }
    }

    void updateYellowStrobe() {
      if (millis() - _lastBlinkMs >= 140) {
        _lastBlinkMs  = millis();
        _leftLedState = !_leftLedState;
        digitalWrite(_led1, _leftLedState ? HIGH : LOW);
        digitalWrite(_led2, _leftLedState ? LOW  : HIGH);
      }
    }

    void yellowAlertChirp() {
      digitalWrite(_led1, HIGH); digitalWrite(_led2, HIGH);
      playSmoothStep(260, 60, 100);
      silence();
    }

    void rejectTone() {
      playSmoothStep(1100, 75, 200);
      silence();
    }

    void redAlertSiren() {
      for (uint8_t wail = 0; wail < 3; wail++) {
        for (uint16_t hp = 760; hp >= 270; hp -= 1) playSmoothStep(hp, 3, 45);
        for (uint16_t hp = 270; hp <= 760; hp += 1) playSmoothStep(hp, 3, 45);
      }
      for (uint8_t yelp = 0; yelp < 8; yelp++) {
        for (uint16_t hp = 720; hp >= 260; hp -= 4) playSmoothStep(hp, 2, 18);
        for (uint16_t hp = 260; hp <= 720; hp += 4) playSmoothStep(hp, 2, 18);
      }
      silence();
      delay(1200);
    }
};

#endif