# Visual steering and wheel-speed experiments

The Android application detects a target marker and obtains its center from the mean of four corners, along with the area of the axis-aligned bounding box. It sends the marker ID, center and area to the ESP32 via UDP. The application retains the last measurement for up to 400 ms during short dropouts.

## Visual controller variants

The three early sketches use horizontal image error to compute a differential-drive correction. They contain proportional and derivative terms; Ki is zero in the recovered configurations. The interval experiment uses Kp = 0.4, with Ki and Kd set to zero. Its comments list candidate control intervals 50, 100, 150, 200 and 300 ms. The selected sketch sets 300 ms and logs at 100 ms, with a LittleFS download interface. The code records time, state, cx, errorX and area. The corresponding output logs were not located, so performance across intervals is unknown.

## Wheel-speed feedback prototype

In the merged variant, image error is converted proportionally into a difference in target RPM. Encoders measure the magnitude of wheel RPM. Target ramping and filtered RPM feed separate controllers; feedforward is derived from the configured DC gain. The correction is computed as Kp times the speed error plus Ki times the accumulated error, with integral and PWM limits. The recovered parameters set Kp_R = Kp_L = 0, Ki_R = 10.9192 and Ki_L = 10.5399. Configured DC gains are 0.27585 and 0.28637 respectively. These are code values, not verified identification or optimal control results.

The merged variant includes target saturation, a dead zone, a near-target stop and a UDP timeout. The visual and wheel-speed control variants must be evaluated separately. Proposed measurements are settling time, overshoot, steady-state error, marker-center RMSE and response to dropouts.
