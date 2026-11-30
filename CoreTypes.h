#ifndef CORE_TYPES_H
#define CORE_TYPES_H

#include <Arduino.h>

class HardwareModule {
  public:
    virtual void begin() = 0;
};

struct FireReading {
  bool detected;
  int16_t strength;
  uint8_t angle;
};

template <uint8_t CAPACITY>
class ReadingQueue {
  private:
    int16_t _buffer[CAPACITY];
    int32_t _runningSum;
    uint8_t _head;
    uint8_t _count;

  public:
    ReadingQueue() : _runningSum(0), _head(0), _count(0) {
      for (uint8_t i = 0; i < CAPACITY; i++) _buffer[i] = 0;
    }

    void clear() {
      _runningSum = 0;
      _head       = 0;
      _count      = 0;
    }

    void push(int16_t value) {
      if (_count == CAPACITY) {
        _runningSum -= _buffer[_head];
      } else {
        _count++;
      }
      _buffer[_head] = value;
      _runningSum   += value;
      _head          = (_head + 1) % CAPACITY;
    }

    int16_t average() const {
      return (_count == 0) ? 0 : (int16_t)(_runningSum / _count);
    }
};

#endif