# Proposed Solution

SAFEOPEN addresses dooring hazards using a layered **Sense → Fuse → Decide → Restrict & Alert** pipeline running on two low-cost, widely available microcontrollers:

1. **Continuous Dual-Mode Sensing**
   - **Ultrasonic ranging (`HC-SR04` on Arduino Uno):** Measures physical proximity every `60 ms`, filters multipath spikes via a 5-sample median filter, and computes closing speed (`cm/s`).
   - **Computer vision (`OV2640` on ESP32-CAM):** Captures frames and provides a structured classification interface (`vehicle` vs. `no_vehicle` with confidence score) via Edge Impulse when a trained model is installed.

2. **Why Both Sensing Modalities Complement Each Other**
   - Ultrasonic sensing provides fast, low-power, lighting-independent distance measurements, even in darkness or when vision inference is slow or unavailable. However, it cannot distinguish a passing vehicle from a static wall or bush.
   - Computer vision adds semantic context—identifying *whether* an approaching object is actually a vehicle—helping confirm threats earlier in the warning zone. However, cameras are sensitive to lighting, occlusion, and compute latency.
   - Fusing both allows SAFEOPEN to stay responsive (via ultrasonic priority), reduce false classification risk (via confidence gating and hysteresis), and **fail safe** when either subsystem degrades.

3. **Deterministic Safety State Machine**
   - A dedicated, hardware-independent C++ module (`safety_logic.h/.cpp`) evaluates every sensor snapshot across five states: `INIT`, `SAFE`, `WARNING`, `DANGER`, and `DEGRADED`.
   - Critical sensor faults or lost camera links never trigger an automatic unrestricted unlock.

4. **Proactive Restriction & Clear Passenger Alerts**
   - During `DANGER`, `WARNING`, `DEGRADED`, or `INIT`, the servo-actuated lock moves smoothly to a configurable restriction angle (prototype default: `90°`, held for at least `2000 ms` after danger clears).
   - High-contrast `SSD1306` OLED messages and distinct color-coded LED patterns tell passengers exactly why the door is unlocked, cautioned, or locked.
