#include "vehicle_detection.h"

#include <Arduino.h>
#include "config.h"

#if defined(SAFEOPEN_USE_EDGE_IMPULSE)
#include SAFEOPEN_EI_MODEL_HEADER
#endif

namespace safeopen {

#if defined(SAFEOPEN_USE_EDGE_IMPULSE)
namespace {

// Context used by the Edge Impulse signal callback to sample directly from an
// RGB565 camera frame using nearest-neighbor resizing without allocating a
// second full-resolution RGB888 buffer.
struct Rgb565SignalCtx {
    const uint8_t* buf;
    uint16_t       srcW;
    uint16_t       srcH;
    uint16_t       dstW;
    uint16_t       dstH;
};

Rgb565SignalCtx g_sigCtx{};

int eiGetDataFromRgb565(size_t offset, size_t length, float* outPtr) {
    const uint32_t totalDst = static_cast<uint32_t>(g_sigCtx.dstW) * g_sigCtx.dstH;

    for (size_t i = 0; i < length; ++i) {
        const size_t pxIdx = offset + i;
        if (pxIdx >= totalDst) {
            outPtr[i] = 0.0f;
            continue;
        }

        const uint16_t dstY = static_cast<uint16_t>(pxIdx / g_sigCtx.dstW);
        const uint16_t dstX = static_cast<uint16_t>(pxIdx % g_sigCtx.dstW);

        const uint16_t srcX = static_cast<uint16_t>(
            (static_cast<uint32_t>(dstX) * g_sigCtx.srcW) / g_sigCtx.dstW);
        const uint16_t srcY = static_cast<uint16_t>(
            (static_cast<uint32_t>(dstY) * g_sigCtx.srcH) / g_sigCtx.dstH);

        const size_t bytePos = (static_cast<size_t>(srcY) * g_sigCtx.srcW + srcX) * 2U;
        // OV2640 outputs big-endian RGB565
        const uint16_t pixel =
            (static_cast<uint16_t>(g_sigCtx.buf[bytePos]) << 8) |
            static_cast<uint16_t>(g_sigCtx.buf[bytePos + 1U]);

        const uint32_t r = ((pixel >> 11) & 0x1FU) * 255U / 31U;
        const uint32_t g = ((pixel >> 5) & 0x3FU) * 255U / 63U;
        const uint32_t b = (pixel & 0x1FU) * 255U / 31U;

        // Edge Impulse image classifiers expect packed 0x00RRGGBB cast to float
        outPtr[i] = static_cast<float>((r << 16) | (g << 8) | b);
    }

    return 0;
}

}  // namespace
#endif  // SAFEOPEN_USE_EDGE_IMPULSE

VehicleDetector::VehicleDetector() : modelAvailable_(false) {}

bool VehicleDetector::begin() {
#if defined(SAFEOPEN_USE_EDGE_IMPULSE)
    modelAvailable_ = true;
    if (cam_cfg::ENABLE_SERIAL_DEBUG) {
        Serial.printf("[AI] Edge Impulse model loaded (%dx%d, labels=%d)\n",
                      EI_CLASSIFIER_INPUT_WIDTH,
                      EI_CLASSIFIER_INPUT_HEIGHT,
                      EI_CLASSIFIER_LABEL_COUNT);
    }
    return true;
#else
    modelAvailable_ = false;
    if (cam_cfg::ENABLE_SERIAL_DEBUG) {
        Serial.println("[AI] No trained Edge Impulse model compiled into firmware.");
        Serial.println("[AI] Reporting inference status: UNAVAIL (fail-safe mode).");
        Serial.println("[AI] See ai_model/inference_integration.md to integrate a model.");
    }
    return false;
#endif
}

DetectionResult VehicleDetector::classify(const camera_fb_t* fb) {
    DetectionResult res{};
    res.status          = DetInferenceStatus::UNAVAILABLE;
    res.label           = DetLabel::UNKNOWN;
    res.confidence      = 0.0f;
    res.confidenceX1000 = 0;
    res.inferenceTimeMs = 0;

#if !defined(SAFEOPEN_USE_EDGE_IMPULSE)
    (void)fb;
    return res;
#else
    if (!modelAvailable_ || fb == nullptr || fb->buf == nullptr ||
        fb->format != PIXFORMAT_RGB565) {
        res.status = DetInferenceStatus::ERROR;
        return res;
    }

    g_sigCtx.buf  = fb->buf;
    g_sigCtx.srcW = static_cast<uint16_t>(fb->width);
    g_sigCtx.srcH = static_cast<uint16_t>(fb->height);
    g_sigCtx.dstW = EI_CLASSIFIER_INPUT_WIDTH;
    g_sigCtx.dstH = EI_CLASSIFIER_INPUT_HEIGHT;

    signal_t signal{};
    signal.total_length = static_cast<size_t>(EI_CLASSIFIER_INPUT_WIDTH) *
                          static_cast<size_t>(EI_CLASSIFIER_INPUT_HEIGHT);
    signal.get_data = &eiGetDataFromRgb565;

    ei_impulse_result_t eiResult{};
    const uint32_t startMs = millis();
    const EI_IMPULSE_ERROR err = run_classifier(&signal, &eiResult, false);
    const uint32_t elapsedMs = static_cast<uint32_t>(millis() - startMs);

    if (err != EI_IMPULSE_OK) {
        res.status          = DetInferenceStatus::ERROR;
        res.inferenceTimeMs = elapsedMs;
        if (cam_cfg::ENABLE_SERIAL_DEBUG) {
            Serial.printf("[AI] Classifier error: %d\n", static_cast<int>(err));
        }
        return res;
    }

    float bestVehicle = 0.0f;
    float bestNoVeh   = 0.0f;

#if EI_CLASSIFIER_OBJECT_DETECTION == 1
    for (uint32_t i = 0; i < eiResult.bounding_boxes_count; ++i) {
        const ei_impulse_result_bounding_box_t& bb = eiResult.bounding_boxes[i];
        if (bb.value <= 0.0f) {
            continue;
        }
        if (strcmp(bb.label, cam_cfg::LABEL_VEHICLE_NAME) == 0 && bb.value > bestVehicle) {
            bestVehicle = bb.value;
        }
    }
    bestNoVeh = 1.0f - bestVehicle;
#else
    for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; ++i) {
        const char* lbl = ei_classifier_inferencing_categories[i];
        const float val = eiResult.classification[i].value;
        if (strcmp(lbl, cam_cfg::LABEL_VEHICLE_NAME) == 0) {
            bestVehicle = val;
        } else if (strcmp(lbl, cam_cfg::LABEL_NO_VEHICLE_NAME) == 0) {
            bestNoVeh = val;
        }
    }
#endif

    res.status          = DetInferenceStatus::OK;
    res.inferenceTimeMs = elapsedMs;

    if (bestVehicle >= cam_cfg::CONFIDENCE_THRESHOLD && bestVehicle >= bestNoVeh) {
        res.label      = DetLabel::VEHICLE;
        res.confidence = bestVehicle;
    } else if (bestNoVeh >= cam_cfg::CONFIDENCE_THRESHOLD) {
        res.label      = DetLabel::NO_VEHICLE;
        res.confidence = bestNoVeh;
    } else {
        // Confidence below threshold: report highest class with raw confidence
        // so the Arduino safety engine can enforce its own threshold check.
        res.label      = (bestVehicle >= bestNoVeh) ? DetLabel::VEHICLE : DetLabel::NO_VEHICLE;
        res.confidence = (bestVehicle >= bestNoVeh) ? bestVehicle : bestNoVeh;
    }

    if (res.confidence < 0.0f) res.confidence = 0.0f;
    if (res.confidence > 1.0f) res.confidence = 1.0f;
    res.confidenceX1000 = static_cast<uint16_t>(res.confidence * 1000.0f + 0.5f);
    return res;
#endif  // SAFEOPEN_USE_EDGE_IMPULSE
}

const char* VehicleDetector::inferenceStatusToken(DetInferenceStatus s) {
    switch (s) {
        case DetInferenceStatus::OK:          return "OK";
        case DetInferenceStatus::ERROR:       return "ERR";
        case DetInferenceStatus::UNAVAILABLE:
        default:                              return "UNAVAIL";
    }
}

const char* VehicleDetector::labelToken(DetLabel l) {
    switch (l) {
        case DetLabel::VEHICLE:    return "VEH";
        case DetLabel::NO_VEHICLE: return "NONE";
        case DetLabel::UNKNOWN:
        default:                   return "UNK";
    }
}

}  // namespace safeopen
