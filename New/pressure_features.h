#ifndef PRESSURE_FEATURES_H
#define PRESSURE_FEATURES_H

#include <math.h>

namespace pressure {

constexpr int SENSOR_COUNT = 12;
constexpr int GRID_ROWS = 2;
constexpr int GRID_COLUMNS = 6;

struct FeatureConfig {
  float dxMm;
  float dyMm;
  float minimumForce;
  int maxKMeansIterations;
};

struct Features {
  bool valid;
  float totalForce;
  float effectiveSensors;
  float centerX1;
  float centerY1;
  float centerX2;
  float centerY2;
  float centerDistanceMm;
  float twoClusterErrorMm2;
  float twoClusterErrorNormalized;
  float clusterForceRatio;
};

struct ClusterFit {
  float centerX1;
  float centerY1;
  float centerX2;
  float centerY2;
  float force1;
  float force2;
  float weightedError;
};

inline float squaredDistance(float x1, float y1, float x2, float y2) {
  const float dx = x1 - x2;
  const float dy = y1 - y2;
  return dx * dx + dy * dy;
}

inline bool assignToNearestCenters(const float forces[SENSOR_COUNT],
                                  float centerX1, float centerY1,
                                  float centerX2, float centerY2,
                                  float dxMm, float dyMm,
                                  int assignments[SENSOR_COUNT],
                                  float &force1, float &force2,
                                  float &weightedX1, float &weightedY1,
                                  float &weightedX2, float &weightedY2,
                                  float &weightedError) {
  force1 = 0.0f;
  force2 = 0.0f;
  weightedX1 = 0.0f;
  weightedY1 = 0.0f;
  weightedX2 = 0.0f;
  weightedY2 = 0.0f;
  weightedError = 0.0f;

  for (int i = 0; i < SENSOR_COUNT; ++i) {
    if (forces[i] <= 0.0f) {
      assignments[i] = -1;
      continue;
    }

    const float x = static_cast<float>(i % GRID_COLUMNS);
    const float y = static_cast<float>(i / GRID_COLUMNS);
    const float xMm = x * dxMm;
    const float yMm = y * dyMm;
    const float distance1 =
        squaredDistance(xMm, yMm, centerX1, centerY1);
    const float distance2 =
        squaredDistance(xMm, yMm, centerX2, centerY2);
    const int cluster = distance1 <= distance2 ? 0 : 1;
    assignments[i] = cluster;

    if (cluster == 0) {
      force1 += forces[i];
      weightedX1 += forces[i] * xMm;
      weightedY1 += forces[i] * yMm;
      weightedError += forces[i] * distance1;
    } else {
      force2 += forces[i];
      weightedX2 += forces[i] * xMm;
      weightedY2 += forces[i] * yMm;
      weightedError += forces[i] * distance2;
    }
  }
  return force1 > 0.0f && force2 > 0.0f;
}

inline bool fitTwoCenters(const float forces[SENSOR_COUNT],
                          const FeatureConfig &config, ClusterFit &bestFit) {
  int activeSensors[SENSOR_COUNT];
  int activeCount = 0;
  for (int i = 0; i < SENSOR_COUNT; ++i) {
    if (forces[i] > 0.0f) {
      activeSensors[activeCount++] = i;
    }
  }

  if (activeCount == 0) {
    return false;
  }

  if (activeCount == 1) {
    const int sensor = activeSensors[0];
    bestFit.centerX1 = static_cast<float>(sensor % GRID_COLUMNS) * config.dxMm;
    bestFit.centerY1 = static_cast<float>(sensor / GRID_COLUMNS) * config.dyMm;
    bestFit.centerX2 = bestFit.centerX1;
    bestFit.centerY2 = bestFit.centerY1;
    bestFit.force1 = forces[sensor];
    bestFit.force2 = 0.0f;
    bestFit.weightedError = 0.0f;
    return true;
  }

  float bestError = INFINITY;
  bool foundFit = false;
  const int maxIterations = config.maxKMeansIterations > 0
                                ? config.maxKMeansIterations
                                : 1;

  // Every pair of occupied sensors is a deterministic K-means initialization.
  for (int first = 0; first < activeCount - 1; ++first) {
    for (int second = first + 1; second < activeCount; ++second) {
      const int firstSensor = activeSensors[first];
      const int secondSensor = activeSensors[second];
      float centerX1 =
          static_cast<float>(firstSensor % GRID_COLUMNS) * config.dxMm;
      float centerY1 =
          static_cast<float>(firstSensor / GRID_COLUMNS) * config.dyMm;
      float centerX2 =
          static_cast<float>(secondSensor % GRID_COLUMNS) * config.dxMm;
      float centerY2 =
          static_cast<float>(secondSensor / GRID_COLUMNS) * config.dyMm;

      bool validFit = true;
      for (int iteration = 0; iteration < maxIterations; ++iteration) {
        int assignments[SENSOR_COUNT];
        float force1, force2, weightedX1, weightedY1;
        float weightedX2, weightedY2, weightedError;
        if (!assignToNearestCenters(
                forces, centerX1, centerY1, centerX2, centerY2, config.dxMm,
                config.dyMm, assignments, force1, force2, weightedX1,
                weightedY1, weightedX2, weightedY2, weightedError)) {
          validFit = false;
          break;
        }

        const float nextX1 = weightedX1 / force1;
        const float nextY1 = weightedY1 / force1;
        const float nextX2 = weightedX2 / force2;
        const float nextY2 = weightedY2 / force2;
        const float shift1 =
            squaredDistance(centerX1, centerY1, nextX1, nextY1);
        const float shift2 =
            squaredDistance(centerX2, centerY2, nextX2, nextY2);
        centerX1 = nextX1;
        centerY1 = nextY1;
        centerX2 = nextX2;
        centerY2 = nextY2;
        if (shift1 + shift2 < 0.0001f) {
          break;
        }
      }

      if (!validFit) {
        continue;
      }

      int assignments[SENSOR_COUNT];
      float force1, force2, weightedX1, weightedY1;
      float weightedX2, weightedY2, weightedError;
      if (!assignToNearestCenters(
              forces, centerX1, centerY1, centerX2, centerY2, config.dxMm,
              config.dyMm, assignments, force1, force2, weightedX1,
              weightedY1, weightedX2, weightedY2, weightedError)) {
        continue;
      }

      if (weightedError < bestError) {
        bestError = weightedError;
        bestFit.centerX1 = centerX1;
        bestFit.centerY1 = centerY1;
        bestFit.centerX2 = centerX2;
        bestFit.centerY2 = centerY2;
        bestFit.force1 = force1;
        bestFit.force2 = force2;
        bestFit.weightedError = weightedError;
        foundFit = true;
      }
    }
  }
  return foundFit;
}

inline bool calculateFeatures(const float inputForces[SENSOR_COUNT],
                              float calibratedForces[SENSOR_COUNT],
                              const FeatureConfig &config, Features &features) {
  features = {};
  if (!(config.dxMm > 0.0f) || !(config.dyMm > 0.0f)) {
    return false;
  }

  float squaredForceSum = 0.0f;
  for (int i = 0; i < SENSOR_COUNT; ++i) {
    float force = inputForces[i];
    if (!isfinite(force) || force < 0.0f || force < config.minimumForce) {
      force = 0.0f;
    }
    calibratedForces[i] = force;
    features.totalForce += force;
    squaredForceSum += force * force;
  }

  if (!(features.totalForce > 0.0f) || !(squaredForceSum > 0.0f)) {
    return false;
  }

  // N_eff is the inverse squared sum of normalized sensor forces.
  features.effectiveSensors =
      (features.totalForce * features.totalForce) / squaredForceSum;

  ClusterFit fit{};
  if (!fitTwoCenters(calibratedForces, config, fit)) {
    return false;
  }

  features.centerX1 = fit.centerX1;
  features.centerY1 = fit.centerY1;
  features.centerX2 = fit.centerX2;
  features.centerY2 = fit.centerY2;
  features.centerDistanceMm =
      sqrtf(squaredDistance(fit.centerX1, fit.centerY1, fit.centerX2,
                            fit.centerY2));
  features.twoClusterErrorMm2 = fit.weightedError / features.totalForce;

  const float lengthX =
      static_cast<float>(GRID_COLUMNS - 1) * config.dxMm;
  const float lengthY =
      static_cast<float>(GRID_ROWS - 1) * config.dyMm;
  const float matrixSizeSquared = lengthX * lengthX + lengthY * lengthY;
  if (matrixSizeSquared > 0.0f) {
    features.twoClusterErrorNormalized =
        features.twoClusterErrorMm2 / matrixSizeSquared;
  }

  const float largerCluster =
      fit.force1 > fit.force2 ? fit.force1 : fit.force2;
  const float smallerCluster =
      fit.force1 < fit.force2 ? fit.force1 : fit.force2;
  features.clusterForceRatio =
      largerCluster > 0.0f ? smallerCluster / largerCluster : 0.0f;
  features.valid = true;
  return true;
}

}  // namespace pressure

#endif
