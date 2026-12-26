# Advantages

Key engineering strengths of the SAFEOPEN prototype design:

1. **Proactive Rather Than Passive:** Instead of only sounding a buzzer after the passenger begins opening the door, SAFEOPEN actively commands a mechanical restriction during `DANGER`, `WARNING`, `INIT`, and faulted `DEGRADED` states.
2. **Modular Dual-Controller Separation:** Real-time proximity sensing and lock actuation stay isolated on the Arduino Uno, unaffected by camera DMA stalls or neural-network inference times on the ESP32-CAM.
3. **Fail-Safe Default Behavior:** Missing vision models, camera faults, invalid ultrasonic streaks, and severed UART links all fail toward restricting the door rather than falsely authorizing an unrestricted opening.
4. **Hardware-Independent Core Logic:** `safety_logic.cpp` and `comm_link.cpp` compile with zero Arduino dependencies, enabling fast automated testing and simulation before hardware assembly.
5. **Low Cost & Open Source:** Built using commodity boards (`Arduino Uno`, `ESP32-CAM`, `HC-SR04`, `SG90/MG996R`, `SSD1306`), PlatformIO, and free open-source libraries—no cloud subscriptions or paid APIs required.
6. **Transparent Inter-Board Diagnostics:** Human-readable, checksummed ASCII UART frames make wiring faults, CRC mismatches, and sensor health immediately visible on any serial monitor.
7. **Easy Configuration & Adaptation:** All pin maps, distances, hold timers, hysteresis margins, and servo angles live in dedicated `config.h` files rather than scattered magic numbers.
8. **Noise-Resilient Filtering:** Median-5 filtering rejects single-sample ultrasonic echo spikes, while hysteresis (`20 cm`), danger hold (`2000 ms`), and recovery debounce (`800 ms`) prevent erratic lock chattering.
