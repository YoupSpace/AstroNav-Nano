#include "attitude.h"

#include <math.h>

namespace {

constexpr float DEG_TO_RAD_F = 0.0174532925f;
constexpr float RAD_TO_DEG_F = 57.2957795f;

void normalise(Attitude &att) {
  float n = sqrtf(att.w * att.w + att.x * att.x + att.y * att.y + att.z * att.z);
  if (n < 1e-6f) {
    att.w = 1.0f;
    att.x = att.y = att.z = 0.0f;
    return;
  }
  float inv = 1.0f / n;
  att.w *= inv;
  att.x *= inv;
  att.y *= inv;
  att.z *= inv;
}

}  // namespace

bool attitudeLevelFromAccel(Attitude &att, float ax, float ay, float az) {
  float n = sqrtf(ax * ax + ay * ay + az * az);
  if (n < 0.5f) {
    return false;
  }
  // At rest the accelerometer reads the gravity reaction: it points up in board coordinates.
  float vx = ax / n;
  float vy = ay / n;
  float vz = az / n;

  // Shortest rotation that turns v into world up (0, 0, 1): axis = v x up, cos = v . up.
  float d = vz;
  if (d < -0.9999f) {
    // Upside down: any horizontal axis works; turn 180 deg about board X.
    att.w = 0.0f;
    att.x = 1.0f;
    att.y = 0.0f;
    att.z = 0.0f;
  } else {
    att.w = 1.0f + d;
    att.x = vy;    // (vx, vy, vz) x (0, 0, 1) = (vy, -vx, 0)
    att.y = -vx;
    att.z = 0.0f;
    normalise(att);
  }
  // Board X pointing up on the pad means a positive X reading of the gravity reaction.
  att.upSign = (vx >= 0.0f) ? 1.0f : -1.0f;
  att.levelled = true;
  return true;
}

void attitudeIntegrateGyro(Attitude &att, float gxDps, float gyDps, float gzDps, float dtSeconds) {
  float wx = gxDps * DEG_TO_RAD_F;
  float wy = gyDps * DEG_TO_RAD_F;
  float wz = gzDps * DEG_TO_RAD_F;
  float rate = sqrtf(wx * wx + wy * wy + wz * wz);
  float angle = rate * dtSeconds;
  if (angle < 1e-9f) {
    return;
  }
  float half = 0.5f * angle;
  float s = sinf(half) / rate;
  float dw = cosf(half);
  float dx = wx * s;
  float dy = wy * s;
  float dz = wz * s;

  // Body-frame rates: q = q * dq.
  float w = att.w * dw - att.x * dx - att.y * dy - att.z * dz;
  float x = att.w * dx + att.x * dw + att.y * dz - att.z * dy;
  float y = att.w * dy - att.x * dz + att.y * dw + att.z * dx;
  float z = att.w * dz + att.x * dy - att.y * dx + att.z * dw;
  att.w = w;
  att.x = x;
  att.y = y;
  att.z = z;
  normalise(att);
}

void attitudeCorrectFromAccel(Attitude &att, float ax, float ay, float az, float kp, float dtSeconds) {
  float n = sqrtf(ax * ax + ay * ay + az * az);
  if (n < 0.5f) {
    return;
  }
  float mx = ax / n;
  float my = ay / n;
  float mz = az / n;
  // Estimated world up in board coordinates: third row of the rotation matrix.
  float vx = 2.0f * (att.x * att.z - att.w * att.y);
  float vy = 2.0f * (att.y * att.z + att.w * att.x);
  float vz = att.w * att.w - att.x * att.x - att.y * att.y + att.z * att.z;
  // Error = measured x estimated; turning by kp * error closes the gap (Mahony P term).
  float ex = my * vz - mz * vy;
  float ey = mz * vx - mx * vz;
  float ez = mx * vy - my * vx;
  attitudeIntegrateGyro(att, kp * ex * RAD_TO_DEG_F, kp * ey * RAD_TO_DEG_F, kp * ez * RAD_TO_DEG_F,
                        dtSeconds);
}

float attitudeWorldUp(const Attitude &att, float ax, float ay, float az) {
  // Third row of the board-to-world rotation matrix.
  float rx = 2.0f * (att.x * att.z - att.w * att.y);
  float ry = 2.0f * (att.y * att.z + att.w * att.x);
  float rz = att.w * att.w - att.x * att.x - att.y * att.y + att.z * att.z;
  return (rx * ax) + (ry * ay) + (rz * az);
}

float attitudeTiltDeg(const Attitude &att) {
  // World Z component of board X rotated into the world frame: 2 (x z - w y).
  float upComponent = 2.0f * (att.x * att.z - att.w * att.y);
  float c = att.upSign * upComponent;
  if (c > 1.0f) {
    c = 1.0f;
  } else if (c < -1.0f) {
    c = -1.0f;
  }
  return acosf(c) * RAD_TO_DEG_F;
}
