# Smart Sock firmware

This firmware is for the second Smart Sock prototype. Both socks use the same code with the device settings described in [`platformio.ini`](platformio.ini). The project targets the ESP32-S3 and uses the Arduino framework with PlatformIO.

The [walking logs from November 2, 2026](../data/README.md) were recorded with an earlier version. The December revisions measure the timing error from the expected half-cycle offset and keep that error separate from the phase separation used by the distance estimate. The revised cue timing still needs validation during walking.

| Module | What it does |
| --- | --- |
| [`src/main.cpp`](src/main.cpp) | Main loop: reads the insole, updates the gait estimate, chooses cues, and runs the closed-loop feedback |
| [`lib/Foot`](lib/Foot) | Connects to the insole over Bluetooth LE and parses its 39-byte frames, resynchronising on the `0xAA` header when a checksum fails |
| [`lib/Position`](lib/Position) | Classifies foot posture and gait phase from pressure, estimates stride time and cycle position, and flags possible freezing from motion |
| [`lib/Mpu6050`](lib/Mpu6050) | Reads the MPU-6050 and fuses gyroscope and accelerometer data with a complementary filter |
| [`lib/DualFoot`](lib/DualFoot) | Exchanges gait summaries with the other sock over ESP-NOW every 50 ms and computes the phase error between the feet |
| [`lib/Motor`](lib/Motor) | Drives the eight vibration motors and plays cue patterns without blocking the main loop |
| [`lib/WebDisplay`](lib/WebDisplay) | Serves the browser dashboard, switches between modes, and records readings to CSV |
| [`lib/Bluetooth`](lib/Bluetooth) | Pushes readings to the Blinker phone app, kept from the first prototype |

The [gait-detection walkthrough](gait-detection.md) explains the pressure rules and stride timing in `Position.cpp`.

## Notes

- I wrote the comments in Chinese. `Motor.cpp` and `Motor.h` have been translated to English.
- The Wi-Fi hotspot name and password, the other sock’s MAC address, and the insole’s Bluetooth address are placeholders in this public copy. Replace them before flashing.
- The Blinker library is installed by PlatformIO from `lib_deps` and is not copied here.
- `ledcSetup` and `ledcAttachPin` in `Motor.cpp` belong to Arduino-ESP32 core 2.x; core 3.x renamed them.

[Back to Smart Sock](../README.md)
