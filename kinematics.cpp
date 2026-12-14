#include "kinematics.h"
#include "config.h"
#include <math.h>

static constexpr float RAD2DEG_F = 57.295779513f;
static constexpr float DEG2RAD_F = 0.01745329252f;

JointAngles Kinematics::getHomeJoints() {
  return { 0.0f, 90.0f, 0.0f };
}

CartesianPos Kinematics::getHomeCartesian() {
  return { INITIAL_X, INITIAL_Y, INITIAL_Z };
}

KinError Kinematics::validateCartesian(const CartesianPos& cart) {
  float r = sqrtf(cart.x * cart.x + cart.y * cart.y);
  if (r < R_MIN || r > R_MAX) return KinError::OUT_OF_R_RANGE;
  if (cart.z < Z_MIN || cart.z > Z_MAX) return KinError::OUT_OF_Z_RANGE;
  return KinError::OK;
}

KinError Kinematics::validateJoints(const JointAngles& joints) {
  if (joints.j1 < J1_MIN_DEG || joints.j1 > J1_MAX_DEG) return KinError::JOINT_LIMIT_EXCEEDED;
  if (joints.j2 < J2_MIN_DEG || joints.j2 > J2_MAX_DEG) return KinError::JOINT_LIMIT_EXCEEDED;
  if (joints.j3 < J3_MIN_DEG || joints.j3 > J3_MAX_DEG) return KinError::JOINT_LIMIT_EXCEEDED;

  // Inter-link angle (lower shank minus upper shank) prevents mechanical self-collision
  float interlink = joints.j2 - joints.j3;
  if (interlink < INTERLINK_MIN_DEG || interlink > INTERLINK_MAX_DEG) {
    return KinError::INTERLINK_COLLISION;
  }
  return KinError::OK;
}

KinError Kinematics::inverse(const CartesianPos& cart, JointAngles& outJoints) {
  KinError envErr = validateCartesian(cart);
  if (envErr != KinError::OK) return envErr;

  float R = sqrtf(cart.x * cart.x + cart.y * cart.y);
  float j1Rad = atan2f(cart.x, cart.y); // 0 along +Y, + toward +X

  // Wrist bearing radial distance (parallel linkage keeps end-effector horizontal)
  float rw = R - END_EFFECTOR_OFFSET;
  float zw = cart.z;

  float d2 = rw * rw + zw * zw;
  float d = sqrtf(d2);

  const float L1 = LOW_SHANK_LENGTH;
  const float L2 = HIGH_SHANK_LENGTH;

  if (d < fabsf(L1 - L2) + 1.0f || d > (L1 + L2) - 1.0f) {
    return KinError::UNREACHABLE_GEOMETRY;
  }

  float cosAlpha = (L1 * L1 + d2 - L2 * L2) / (2.0f * L1 * d);
  if (cosAlpha < -1.0f || cosAlpha > 1.0f) {
    return KinError::UNREACHABLE_GEOMETRY;
  }

  float phi = atan2f(zw, rw);
  float alpha = acosf(cosAlpha);

  // Elbow-up configuration (matches robotArm_v0.81 geometry)
  float j2Rad = phi + alpha;

  // Elbow coordinates in radial plane
  float re = L1 * cosf(j2Rad);
  float ze = L1 * sinf(j2Rad);

  // Upper shank absolute angle from horizontal +r axis
  float j3Rad = atan2f(zw - ze, rw - re);

  outJoints.j1 = j1Rad * RAD2DEG_F;
  outJoints.j2 = j2Rad * RAD2DEG_F;
  outJoints.j3 = j3Rad * RAD2DEG_F;

  return validateJoints(outJoints);
}

CartesianPos Kinematics::forward(const JointAngles& joints) {
  float j1Rad = joints.j1 * DEG2RAD_F;
  float j2Rad = joints.j2 * DEG2RAD_F;
  float j3Rad = joints.j3 * DEG2RAD_F;

  float rw = LOW_SHANK_LENGTH * cosf(j2Rad) + HIGH_SHANK_LENGTH * cosf(j3Rad);
  float z  = LOW_SHANK_LENGTH * sinf(j2Rad) + HIGH_SHANK_LENGTH * sinf(j3Rad);
  float R  = rw + END_EFFECTOR_OFFSET;

  CartesianPos out;
  out.x = R * sinf(j1Rad);
  out.y = R * cosf(j1Rad);
  out.z = z;
  return out;
}

StepPos Kinematics::jointsToSteps(const JointAngles& joints) {
  // Home pose (J1=0, J2=90, J3=0) corresponds to step (0, 0, 0)
  // Homing seekDir=-1 moves Y backward (J2>90) and X upward (J3>0),
  // so +steps on Y leans forward (J2<90) and +steps on X tilts downward (J3<0).
  StepPos s;
  s.zSteps =  lroundf((joints.j1 - 0.0f)  * Z_STEPS_PER_DEG);
  s.ySteps = -lroundf((joints.j2 - 90.0f) * Y_STEPS_PER_DEG);
  s.xSteps = -lroundf((joints.j3 - 0.0f)  * X_STEPS_PER_DEG);
  return s;
}

JointAngles Kinematics::stepsToJoints(const StepPos& steps) {
  JointAngles j;
  j.j1 = 0.0f  + ((float)steps.zSteps / Z_STEPS_PER_DEG);
  j.j2 = 90.0f - ((float)steps.ySteps / Y_STEPS_PER_DEG);
  j.j3 = 0.0f  - ((float)steps.xSteps / X_STEPS_PER_DEG);
  return j;
}

const char* Kinematics::errorToString(KinError err) {
  switch (err) {
    case KinError::OK:                   return "OK";
    case KinError::OUT_OF_R_RANGE:       return "ERR_OUT_OF_R_RANGE";
    case KinError::OUT_OF_Z_RANGE:       return "ERR_OUT_OF_Z_RANGE";
    case KinError::UNREACHABLE_GEOMETRY: return "ERR_UNREACHABLE";
    case KinError::JOINT_LIMIT_EXCEEDED: return "ERR_JOINT_LIMIT";
    case KinError::INTERLINK_COLLISION:  return "ERR_INTERLINK_COLLISION";
    default:                             return "ERR_UNKNOWN";
  }
}
