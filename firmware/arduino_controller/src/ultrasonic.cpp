#include "ultrasonic.h"

#include <Arduino.h>
#include "config.h"

namespace safeopen {

UltrasonicSensor::UltrasonicSensor(uint8_t trigPin, uint8_t echoPin)
    : trigPin_(trigPin),
      echoPin_(echoPin),
      lastSampleMs_(0),
      window_{},
      windowCount_(0),
      windowIndex_(0),
      hasPrevFiltered_(false),
      prevFilteredCm_(0.0f),
      prevFilteredMs_(0),
      last_{false, 0.0f, 0.0f, 0.0f, 0, 0} {}

void UltrasonicSensor::begin() {
    pinMode(trigPin_, OUTPUT);
    pinMode(echoPin_, INPUT);
    digitalWrite(trigPin_, LOW);
    lastSampleMs_ = millis();
}

float UltrasonicSensor::computeMedian(const float* samples, uint8_t count) {
    if (count == 0) {
        return 0.0f;
    }

    float sorted[MAX_WINDOW];
    const uint8_t n = (count > MAX_WINDOW) ? MAX_WINDOW : count;
    for (uint8_t i = 0; i < n; ++i) {
        sorted[i] = samples[i];
    }

    // Insertion sort is compact and fast for small odd windows (n <= 9)
    for (uint8_t i = 1; i < n; ++i) {
        const float key = sorted[i];
        int8_t j = static_cast<int8_t>(i) - 1;
        while (j >= 0 && sorted[j] > key) {
            sorted[j + 1] = sorted[j];
            --j;
        }
        sorted[j + 1] = key;
    }

    return sorted[n / 2];
}

float UltrasonicSensor::readSingleDistanceCm(bool& valid) const {
    // Emit clean 10 us trigger pulse
    digitalWrite(trigPin_, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin_, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin_, LOW);

    // Bounded echo wait prevents blocking the control loop if echo is lost
    const unsigned long durationUs = pulseIn(echoPin_, HIGH, cfg::ULTRASONIC_TIMEOUT_US);
    if (durationUs == 0UL) {
        valid = false;
        return 0.0f;
    }

    // Speed of sound ~0.0343 cm/us (round-trip divided by 2)
    const float distanceCm = (static_cast<float>(durationUs) * 0.0343f) * 0.5f;
    if (distanceCm < cfg::ULTRASONIC_MIN_CM || distanceCm > cfg::ULTRASONIC_MAX_CM) {
        valid = false;
        return distanceCm;
    }

    valid = true;
    return distanceCm;
}

bool UltrasonicSensor::update(uint32_t nowMs) {
    if (static_cast<uint32_t>(nowMs - lastSampleMs_) < cfg::ULTRASONIC_INTERVAL_MS) {
        return false;
    }
    lastSampleMs_ = nowMs;

    bool ok = false;
    const float rawCm = readSingleDistanceCm(ok);
    last_.timestampMs   = nowMs;
    last_.rawDistanceCm = rawCm;

    if (!ok) {
        last_.valid = false;
        if (last_.invalidStreak < 255) {
            ++last_.invalidStreak;
        }
        last_.approachSpeedCmPerS = 0.0f;
        return true;
    }

    // Valid sample: update circular median window
    const uint8_t targetWin = (cfg::ULTRASONIC_WINDOW_SIZE <= MAX_WINDOW)
                                  ? cfg::ULTRASONIC_WINDOW_SIZE
                                  : MAX_WINDOW;
    window_[windowIndex_] = rawCm;
    windowIndex_ = static_cast<uint8_t>((windowIndex_ + 1) % targetWin);
    if (windowCount_ < targetWin) {
        ++windowCount_;
    }

    const float filteredCm = computeMedian(window_, windowCount_);

    // Estimate closing speed (positive = approaching sensor)
    float approachCmPerS = 0.0f;
    if (hasPrevFiltered_) {
        const uint32_t dtMs = static_cast<uint32_t>(nowMs - prevFilteredMs_);
        if (dtMs >= cfg::ULTRASONIC_INTERVAL_MS) {
            const float dtSec = static_cast<float>(dtMs) * 0.001f;
            approachCmPerS = (prevFilteredCm_ - filteredCm) / dtSec;
        }
    }

    prevFilteredCm_           = filteredCm;
    prevFilteredMs_           = nowMs;
    hasPrevFiltered_          = true;
    last_.valid               = true;
    last_.filteredDistanceCm  = filteredCm;
    last_.approachSpeedCmPerS = approachCmPerS;
    last_.invalidStreak       = 0;
    return true;
}

}  // namespace safeopen
