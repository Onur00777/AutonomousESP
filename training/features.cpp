// Scans on stdin, one row per cluster on stdout: 12 features and 1 for a cone, 0 for anything else.
// Uses the code of the firmware, so the network learns exactly what the board computes.
#include "../firmware/LidarReceiver/ConeFeatures.h"
#include <cstdio>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

int main() {
#ifdef _WIN32
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  static LidarScan scan;
  static ScanClusters clusters;
  static float cones[512][2];
  int32_t near;
  while (std::fread(scan.distances, 2, 360, stdin) == 360 && std::fread(&near, 4, 1, stdin) == 1 && near <= 512 &&
         std::fread(cones, 8, near, stdin) == size_t(near)) {
    clusters.find(scan);
    for (int k = 0; k < clusters.count; ++k) {
      float row[ScanClusters::featureCount + 1], features[ScanClusters::featureCount];
      clusters.describe(k, features);
      memcpy(row, features, sizeof(features));
      row[ScanClusters::featureCount] = 0;
      for (int i = 0; i < near; ++i) {
        if (hypotf(cones[i][0] - clusters.centers[k].x, cones[i][1] - clusters.centers[k].y) < 0.25f) row[ScanClusters::featureCount] = 1;
      }
      std::fwrite(row, sizeof(row), 1, stdout);
    }
  }
}
