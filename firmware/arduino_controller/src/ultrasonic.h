#ifndef SAFEOPEN_ULTRASONIC_H
#define SAFEOPEN_ULTRASONIC_H

#include <stdint.h>

namespace safeopen {

struct UltrasonicReading {
    bool     valid;
    float    rawDistanceCm;
    float    filteredDistanceCm;
    float    approachSpeedCmPerS;  // Positive when object moves closer
    uint8_t  invalidStreak;
    uint32_t timestampMs;
};

class UltrasonicSensor {
public:
    UltrasonicSensor(uint8_t trigPin, uint8_t echoPin);

    void begin();

    // Non-blocking scheduled update; returns true when a new sample was taken.
    bool update(uint32_t nowMs);

    const UltrasonicReading& latest() const { return last_; }

    // Pure helper exposed for unit testing of median filtering
    static float computeMedian(const float* samples, uint8_t count);

private:
    static constexpr uint8_t MAX_WINDOW = 9;

    uint8_t  trigPin_;
    uint8_t  echoPin_;
    uint32_t lastSampleMs_;
    float    window_[MAX_WINDOW];
    uint8_t  windowCount_;
    uint8_t  windowIndex_;
    bool     hasPrevFiltered_;
    float    prevFilteredCm_;
    uint32_t prevFilteredMs_;
    UltrasonicReading last_;

    float readSingleDistanceCm(bool& valid) const;
};

}  // namespace safeopen

#endif  // SAFEOPEN_ULTRASONIC_H
