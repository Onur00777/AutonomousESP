#pragma once

#include "ConeFeatures.h"
#include "ConeWeights.h"

// A small neural network that tells cones from people, tyres, barriers and grass: 12 numbers in, layers of 16 and
// 8 neurons, one number out. Weights and signals are 8 bit integers, trained in training/train.py.
class ConeNet {
 public:
  // Evidence for a cone in this one look, as log odds. Positive means cone.
  static float evidence(const float (&features)[ScanClusters::featureCount]) {
    int8_t input[ScanClusters::featureCount], first[16], second[8];
    for (int i = 0; i < ScanClusters::featureCount; ++i) input[i] = int8_t(lroundf(bound(features[i] * 64, -127, 127)));
    layer(input, cone_net::weight0, cone_net::bias0, cone_net::multiplier0, cone_net::shift0, first);
    layer(first, cone_net::weight1, cone_net::bias1, cone_net::multiplier1, cone_net::shift1, second);
    return scaled(neuron(second, cone_net::weight2[0], cone_net::bias2[0]), cone_net::multiplier2, cone_net::shift2) / 16.0f;
  }

 private:
  template <int inputs>
  static int32_t neuron(const int8_t (&input)[inputs], const int8_t (&weight)[inputs], int32_t bias) {
    int32_t sum = bias;
    for (int i = 0; i < inputs; ++i) sum += int32_t(input[i]) * weight[i];
    return sum;
  }

  // Back to the range of the next layer, with integers only
  static int32_t scaled(int32_t sum, int32_t multiplier, int shift) {
    return int32_t((int64_t(sum) * multiplier + (int64_t(1) << (shift - 1))) >> shift);
  }

  template <int inputs, int outputs>
  static void layer(const int8_t (&input)[inputs], const int8_t (&weight)[outputs][inputs], const int32_t (&bias)[outputs],
                    int32_t multiplier, int shift, int8_t (&output)[outputs]) {
    for (int k = 0; k < outputs; ++k) {
      const int32_t value = scaled(neuron(input, weight[k], bias[k]), multiplier, shift);
      output[k] = int8_t(value < 0 ? 0 : value > 127 ? 127 : value);  // ReLU
    }
  }
};
