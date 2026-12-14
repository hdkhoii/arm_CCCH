#pragma once
#include <Arduino.h>

struct CartesianPos {
  float x; // mm (Left -, Right +)
  float y; // mm (Forward +)
  float z; // mm (Up +, Down -)
};

struct JointAngles {
  float j1; // Base rotation (deg), 0 = facing front (+Y), + = right (+X)
  float j2; // Shoulder / Lower shank (deg), 90 = vertical up
  float j3; // Elbow / Upper shank (deg), 0 = horizontal forward
};

struct StepPos {
  int32_t xSteps; // Elbow / J3
  int32_t ySteps; // Shoulder / J2
  int32_t zSteps; // Base / J1
};

enum class KinError : uint8_t {
  OK = 0,
  OUT_OF_R_RANGE,
  OUT_OF_Z_RANGE,
  UNREACHABLE_GEOMETRY,
  JOINT_LIMIT_EXCEEDED,
  INTERLINK_COLLISION
};

class Kinematics {
public:
  // Inverse Kinematics: (X, Y, Z) -> (J1, J2, J3) with full workspace & collision check
  static KinError inverse(const CartesianPos& cart, JointAngles& outJoints);

  // Forward Kinematics: (J1, J2, J3) -> (X, Y, Z)
  static CartesianPos forward(const JointAngles& joints);

  // Validate joint angles against soft limits & inter-link collision guard
  static KinError validateJoints(const JointAngles& joints);

  // Validate Cartesian point against cylindrical envelope (R_MIN/MAX, Z_MIN/MAX)
  static KinError validateCartesian(const CartesianPos& cart);

  // Convert between joint angles (deg) and stepper positions (steps relative to Home pose)
  static StepPos jointsToSteps(const JointAngles& joints);
  static JointAngles stepsToJoints(const StepPos& steps);

  // Home pose helpers
  static JointAngles getHomeJoints();
  static CartesianPos getHomeCartesian();

  static const char* errorToString(KinError err);
};
