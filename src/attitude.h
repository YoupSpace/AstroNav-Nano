#pragma once

#include <stdint.h>

// Gyro-based attitude estimate (see docs/STAGING_AND_ATTITUDE_DESIGN.md).
// Pure maths, no hardware access: the caller reads the IMU and passes the values in.
// Board X is the rocket's long axis. World Z points up.

struct Attitude {
  // Unit quaternion that rotates board vectors into the world frame (w, x, y, z).
  float w = 1.0f;
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  // +1 or -1: which way board X pointed (up or down) when the attitude was levelled.
  float upSign = 1.0f;
  bool levelled = false;
};

// Sets the attitude from an accelerometer reading at rest (gravity reaction, in g).
// Yaw is set to 0. Returns false (attitude unchanged) if the vector is too short to use.
bool attitudeLevelFromAccel(Attitude &att, float ax, float ay, float az);

// Rotates the attitude by the body rates (deg/s, bias already removed) over dtSeconds.
// Uses the exact axis-angle step, so a constant rate within the step is integrated exactly.
void attitudeIntegrateGyro(Attitude &att, float gxDps, float gyDps, float gzDps, float dtSeconds);

// Pulls the attitude toward the "up" the accelerometer measures (gravity reaction, in g), at
// kp rad/s per radian of error, over dtSeconds. Only for when gravity is the main force
// (on the pad): never under thrust or in free fall. Yaw is not observable and is left alone.
void attitudeCorrectFromAccel(Attitude &att, float ax, float ay, float az, float kp, float dtSeconds);

// World-up component (g) of a board-frame vector such as an accelerometer reading.
float attitudeWorldUp(const Attitude &att, float ax, float ay, float az);

// Angle in degrees between the rocket's long axis and vertical, 0 = pointing straight up the
// way it stood when levelled, 180 = upside down.
float attitudeTiltDeg(const Attitude &att);
