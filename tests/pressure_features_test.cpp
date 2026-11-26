#include "../New/pressure_features.h"

#include <cmath>
#include <cstdio>
#include <limits>

namespace {

const pressure::FeatureConfig CONFIG = {20};
constexpr float EPSILON = 0.001f;

bool closeTo(float actual, float expected, float tolerance = EPSILON) {
  return std::fabs(actual - expected) <= tolerance;
}

bool runCase(const char *name, const float input[pressure::SENSOR_COUNT],
             bool expectedValid, float expectedEffective,
             float expectedDistance, bool expectNonzeroError,
             float expectedRatio) {
  float forces[pressure::SENSOR_COUNT];
  pressure::Features features{};
  const bool valid =
      pressure::calculateFeatures(input, forces, CONFIG, features);
  const bool passed =
      valid == expectedValid &&
      (!expectedValid ||
       (closeTo(features.effectiveSensors, expectedEffective) &&
        closeTo(features.centerDistanceGridUnits, expectedDistance) &&
        (expectNonzeroError
             ? features.twoClusterErrorGridUnitsSquared > 0.0f
             : closeTo(features.twoClusterErrorGridUnitsSquared, 0.0f)) &&
        closeTo(features.clusterForceRatio, expectedRatio)));

  std::printf(
      "%s,%s,total=%.3f,neff=%.3f,c1=(%.2f,%.2f),c2=(%.2f,%.2f),"
      "D12_grid=%.3f,E2_grid=%.3f,E2_norm=%.6f,R=%.3f\n",
      passed ? "PASS" : "FAIL", name, features.totalForce,
      features.effectiveSensors, features.centerX1, features.centerY1,
      features.centerX2, features.centerY2, features.centerDistanceGridUnits,
      features.twoClusterErrorGridUnitsSquared, features.twoClusterErrorNormalized,
      features.clusterForceRatio);
  return passed;
}

}  // namespace

int main() {
  float forces[pressure::SENSOR_COUNT] = {};
  bool passed = true;

  forces[0] = 1.0f;
  forces[9] = 1.0f;
  passed &= runCase("two_equal_separated", forces, true, 2.0f,
                    std::sqrt(17.0f), false, 1.0f);

  for (float &force : forces) {
    force = 0.0f;
  }
  forces[0] = 1.0f;
  forces[1] = 1.0f;
  passed &= runCase("two_equal_close", forces, true, 2.0f, 1.0f, false,
                    1.0f);

  for (float &force : forces) {
    force = 0.0f;
  }
  for (int i = 0; i < pressure::GRID_COLUMNS; ++i) {
    forces[i] = 1.0f;
  }
  passed &= runCase("one_broad_region", forces, true, 5.0f, 2.5f, true,
                    2.0f / 3.0f);

  for (float &force : forces) {
    force = 0.0f;
  }
  forces[0] = 9.0f;
  forces[9] = 1.0f;
  passed &= runCase("dominant_and_small", forces, true, 1.0f / 0.82f,
                    std::sqrt(17.0f), false, 1.0f / 9.0f);

  for (float &force : forces) {
    force = 1.0f;
  }
  passed &= runCase("uniform_all_sensors", forces, true, 10.0f, 2.5f, true,
                    2.0f / 3.0f);

  for (float &force : forces) {
    force = 0.0f;
  }
  passed &= runCase("zero_force", forces, false, 0.0f, 0.0f, false, 0.0f);

  forces[0] = std::numeric_limits<float>::quiet_NaN();
  forces[1] = -5.0f;
  forces[2] = 1.0f;
  passed &= runCase("invalid_readings", forces, false, 0.0f, 0.0f, false,
                    0.0f);

  float preservedForces[pressure::SENSOR_COUNT];
  pressure::Features invalidFeatures{};
  const bool invalidValid =
      pressure::calculateFeatures(forces, preservedForces, CONFIG,
                                  invalidFeatures);
  const bool negativePreserved =
      !invalidValid && preservedForces[1] == -5.0f;
  std::printf("%s,negative_reading_preserved,value=%.1f\n",
              negativePreserved ? "PASS" : "FAIL", preservedForces[1]);
  passed &= negativePreserved;

  return passed ? 0 : 1;
}
