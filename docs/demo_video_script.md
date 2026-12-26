# Demonstration Video Script & Storyboard (≤ 2 Minutes)

> **Important Status Notice:** No physical prototype footage has been recorded yet. All scenes below marked **[SIMULATION]** represent software simulation or architecture visuals and must be clearly labeled on screen as *Simulated*—never presented as live physical hardware output. When physical hardware is assembled, replace those scenes with genuine bench recordings following the checklist at the end.

**Target Duration:** `1:55` (under 2:00 maximum)  
**Resolution:** 1080p (`1920×1080`), 30 fps, landscape  
**Audio:** Clear narration + subtle screen captions

---

## Timeline & Storyboard

| Time | Segment | Visual / Source | Narration Script | On-Screen Label |
|---|---|---|---|---|
| `0:00 – 0:15` | **Opening Introduction** | Title card: `SAFEOPEN` + brief subtitle "Proactive Vehicle Door Lock and Alert System" | "Every year, cyclists, motorcyclists, and road users are injured when vehicle doors swing open into approaching traffic. SAFEOPEN is an embedded safety prototype built to stop unsafe openings before they happen." | Title Slide |
| `0:15 – 0:30` | **Problem Statement** | Clean graphic showing blind spot behind a parked car door + approaching bicycle/scooter | "Passive warning beeps rely purely on human reaction time. In noisy streets or distracted moments, passengers open the door before noticing approaching traffic." | Concept Graphic |
| `0:30 – 0:50` | **System Architecture** | Show `assets/diagrams/system_architecture.png` with callouts for HC-SR04, ESP32-CAM, Arduino Uno, Servo, OLED | "SAFEOPEN separates sensing from actuation. An HC-SR04 ultrasonic sensor measures proximity every 60 ms with median filtering, while an ESP32-CAM provides a structured Edge Impulse vision interface over checksummed UART. An Arduino Uno runs the safety state machine, OLED display, LEDs, and servo lock." | Architecture Diagram |
| `0:50 – 1:10` | **Safe & Warning Scenarios** | **[SIMULATION]** Screen recording of `simulate_safeopen.py` running `safe_clear` (250 cm, `NONE`) then `warning_zone` (130 cm) | "In simulation, when all sensors are healthy and clear at 250 cm, the state machine reports SAFE and unlocks the door. When an object enters the warning zone at 130 cm, it shifts to WARNING and restricts door movement." | **SIMULATION** — Software Test Run |
| `1:10 – 1:30` | **Danger & Door-Lock Response** | **[SIMULATION]** Screen recording of `danger_zone` (45 cm) + `danger_recovery` holding `90°` lock for `2000 ms`, plus `state_machine.png` inset | "Inside 80 cm—or when ultrasonic and vision jointly confirm a vehicle—SAFEOPEN triggers DANGER, flashes the red alert, holds the configurable 90-degree bench lock for at least 2 seconds, and only unlocks after clearance and debounce complete." | **SIMULATION** — Logic & Timing |
| `1:30 – 1:43` | **Fail-Safe Behavior** | **[SIMULATION]** Screen recording showing `invalid_ultrasonic`, `camera_init_fail`, and `comm_timeout` all resolving to `DEGRADED / LOCKED` | "Crucially, if a sensor fails, the camera is unavailable, or the UART link drops, SAFEOPEN fails safe into DEGRADED mode instead of blindly unlocking." | **SIMULATION** — Fault Handling |
| `1:43 – 1:55` | **Limitations & Closing** | Summary card listing current status (firmware & tests complete; physical rig & model training next) + repo link | "Today, the modular firmware, UART protocol, and automated tests are complete. Next steps are physical rig validation, Edge Impulse model training, and automotive-grade radar scaling. Thank you for watching SAFEOPEN." | Status & Closing Card |

---

## Guide for Recording Genuine Hardware Footage (Once Assembled)

When physical hardware is built, replace the **[SIMULATION]** segments with real uncut clips:

1. **Lighting & Framing:** Film the miniature hinged door, OLED display, LEDs, servo arm, and moving target object (e.g., RC car/toy vehicle) in a single steady shot so viewers can verify cause and effect without jump cuts.
2. **Real-Time Audio/Serial Overlay:** Optionally capture the Arduino USB serial monitor (`115200` baud) side-by-side showing `[STATE]` transitions as the target approaches and clears.
3. **Mandatory Shots:**
   - Power-on showing servo starting at restricted angle (`90°`).
   - Clear path → Green LED + OLED `CLEAR` + servo unlocked (`0°`).
   - Target approaching into warning zone → Amber LED + restriction.
   - Target entering danger zone → Red LED rapid blink + `STOP! DOOR LOCKED` + `2 s` hold after removal.
   - One live fault test (e.g., unplugging the UART or ultrasonic ECHO wire) showing fail-safe `DEGRADED` lock.
4. **Honesty Check:** Clearly state whether the Edge Impulse model is loaded or running in `UNAVAIL` fail-safe mode during the recording.
