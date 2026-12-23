# Vision-Guided Mobile Robot

![Android](https://img.shields.io/badge/Android-CameraX-3DDC84)
![OpenCV](https://img.shields.io/badge/OpenCV-ArUco-5C3EE8)
![ESP32](https://img.shields.io/badge/ESP32-Control-E7352C)
[![MIT](https://img.shields.io/badge/License-MIT-555555)](LICENSE)

A differential-drive mobile robot prototype that follows an ArUco marker using an Android camera and ESP32 motor control. The project explores visual steering, controller parameter tuning and encoder-based wheel-speed feedback.

## System pipeline

```mermaid
flowchart LR
    A["Android CameraX"] --> B["OpenCV ArUco detector"]
    B --> C["Center x and bounding-box area"]
    C -->|"Wi-Fi UDP"| D["ESP32 state machine"]
    D --> E["Steering and wheel-speed control"]
    E --> F["TB6612 / DC motors"]
    F -->|"Encoders in PI variant"| E
```

The Java app processes camera frames, searches dictionary DICT_4X4_50 for marker ID 7, displays an overlay and sends packets to the ESP32 access point. The controller uses FOUND/HOLD/LOST/TIMEOUT states and a near-target stop condition.

## Control experiments

The repository retains the original control variants as separate sketches. The table reports coefficients found in the implementations, not measured performance.

| Sketch | Controller | Recorded gains or settings |
| --- | --- | --- |
| `vision_pd_web_tuning` | Visual PD, web parameter controls | Kp = 0.35, Kd = 0.06, Ki = 0 |
| `vision_pd_fixed_interval` | Visual PD | Kp = 0.22, Ki = 0, Kd = 0.08 |
| `control_interval_experiment` | Visual P, PID-capable code | Kp = 0.4, Ki = Kd = 0 |
| `wheel_speed_pi` | Proportional visual steering, independent wheel PI with feedforward | Configured Kp = 0 for both wheel loops, nonzero Ki |

The interval experiment includes configurations for 50, 100, 150, 200 and 300 ms and CSV logging of marker center, error and area. The available sketch selects 300 ms. The experiment logs and a final tuning comparison have not been recovered. No claims of optimal gains, tracking RMSE, rise time or settling time are made.

## Engineering highlights

- CameraX ImageAnalysis and the OpenCV ArUco detector with marker overlay and a short lost-marker hold.
- UDP vision packets at port 4210 and explicit robot state transitions, including timeout stopping.
- Steering based on image-center error and speed/stop conditions based on marker area.
- Separate wheel-speed feedback prototype using encoder interrupts, filtered RPM, ramped targets, feedforward and integral clamping.

## Quick start

1. Open `android/` in Android Studio. The included Gradle wrapper and Android SDK configuration require compile SDK 36.1, compatible JDK and Android API 24 or newer for deployment.
2. Build with `./gradlew :app:assembleDebug` inside `android/`.
3. Open **one** firmware sketch in Arduino IDE with the ESP32 board package. Review its pin mapping, motor direction, driver and encoder configuration before uploading.
4. Change the demonstration Wi-Fi access point password in the selected sketch, connect the phone to its AP, grant camera permission and point the camera at the included [ID 7 marker](docs/aruco-id7.png). The app sends to 192.168.4.1:4210.
5. Test first with wheels raised and verify timeout/stop behavior. The web-tuning variant offers a local HTTP interface. The interval variant logs to LittleFS.

## Repository layout

- `android/` — Android tracking and communication application, including Gradle wrapper.
- `firmware/` — independent control experiment sketches.
- `docs/` — controller methodology, marker and state-machine documentation.

## Limitations and future work

The project is a control prototype. Full PID tuning and experimental comparison of control periods remain unfinished. Marker area is a proxy for proximity and is not a calibrated physical distance. The merged wheel PI implementation is an additional control variant, with no recovered quantitative validation of closed-loop performance. A calibrated camera model, recorded response curves, systematic gain tuning and trajectory metrics would support a stronger comparison.

## References

- [OpenCV ArUco marker detection](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html)
- [CameraX ImageAnalysis](https://developer.android.com/media/camera/camerax/analyze)
- [ESP32 Arduino core](https://github.com/espressif/arduino-esp32)

## Author

**Pham Quang Huy** — Hanoi University of Science and Technology (HUST)  
[GitHub](https://github.com/quanghuy-pham)

Licensed under the [MIT License](LICENSE).
