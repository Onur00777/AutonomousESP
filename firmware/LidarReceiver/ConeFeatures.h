#pragma once

#include "LidarDecoder.h"

// Groups of neighbouring LiDAR returns, and the numbers that describe each group to the network.
class ScanClusters {
 public:
  static constexpr int capacity = 64, featureCount = 12;
  Point centers[capacity];
  int count = 0;

  void find(const LidarScan& scan) {
    count = points = 0;
    int last = -10;
    Point sum = {}, previous = {};
    int hits = 0;
    // Start behind the vehicle so a cone straddling 359/0 stays in one cluster.
    for (int i = 0; i <= 360; ++i) {
      const int degree = (i + 180) % 360;
      const uint16_t mm = i < 360 ? scan.distances[degree] : 0;
      if (!mm && i < 360) continue;
      const float angle = degree * 0.01745329252f;
      const float range = mm * 0.001f;
      const Point p = {range * cosf(angle), range * sinf(angle)};
      if (hits && (!mm || i - last > 2 || hypotf(p.x - previous.x, p.y - previous.y) > 0.35f)) {
        const float length = hypotf(sum.x, sum.y);
        if (length > 0 && count < capacity) {
          // Approximate the cone centre from its visible face.
          const float scale = 1.0f / hits + 0.13f / length;
          firstPoint[count] = int16_t(points - hits);
          size[count] = int16_t(hits);
          span[count] = int16_t(last - start + 1);
          centers[count++] = {sum.x * scale, sum.y * scale};
        }
        hits = 0;
        sum = {};
      }
      if (!mm) break;
      if (!hits) start = i;
      returns[points++] = p;
      sum.x += p.x;
      sum.y += p.y;
      previous = p;
      last = i;
      ++hits;
    }
  }

  // About -1 to 1 each. A cone is a round thing of a known size that stands alone or in a row.
  void describe(int k, float (&f)[featureCount]) const {
    const Point* p = returns + firstPoint[k];
    const int n = size[k];
    const float range = fmaxf(0.3f, length(centers[k]));
    const float expected = 2 * asinf(fminf(1, 0.16f / range)) * 57.29578f + 0.4f;
    const float width = length(difference(p[n - 1], p[0]));
    float round = 0, jump = 0, bulge = 0;
    for (int i = 0; i < n; ++i) {
      const float off = length(difference(p[i], centers[k])) - 0.16f;
      round += off * off;
      if (i) jump = fmaxf(jump, length(difference(p[i], p[i - 1])));
    }
    if (n >= 3) {
      // How far the middle stands out towards the car, compared with the ends
      bulge = 0.5f * (length(p[0]) + length(p[n - 1])) - length(p[n / 2]);
    }
    float near1 = 9, near2 = 9;
    int crowd = 0, first = k;
    for (int j = 0; j < count; ++j) {
      if (j == k) continue;
      const float d = length(difference(centers[j], centers[k]));
      crowd += d < 1.3f;
      if (d < near1) {
        near2 = near1;
        near1 = d;
        first = j;
      } else if (d < near2) {
        near2 = d;
      }
    }
    const float neighbour = fmaxf(0.3f, length(centers[first]));
    f[0] = range / 7.5f - 1;
    f[1] = fminf(2, n / expected) - 1;
    f[2] = fminf(2, width / 0.25f) - 1;
    f[3] = fminf(2, sqrtf(round / n) / 0.05f) - 1;
    f[4] = bound(bulge / 0.08f, -1.5f, 1.5f);
    f[5] = fminf(2, jump / 0.12f) - 1;
    f[6] = fminf(2, float(span[k] - n));
    f[7] = fminf(2, near1 / 1.6f) - 1;
    f[8] = fminf(2, near2 / 2.4f) - 1;
    f[9] = fminf(4, float(crowd)) / 2 - 1;
    f[10] = fminf(2, size[first] / (2 * asinf(fminf(1, 0.16f / neighbour)) * 57.29578f + 0.4f)) - 1;
    f[11] = fminf(2, n / 4.0f) - 1;
  }

 private:
  Point returns[360];
  int16_t firstPoint[capacity], size[capacity], span[capacity];
  int points = 0, start = 0;
};
