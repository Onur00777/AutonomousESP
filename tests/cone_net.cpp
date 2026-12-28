// The network of the firmware must give exactly the results that training/train.py computed.
#include "../firmware/LidarReceiver/ConeNet.h"
#include <cassert>
#include <cstdio>

int main(int argc, char** argv) {
  std::FILE* file = std::fopen(argc > 1 ? argv[1] : "training/check.bin", "rb");
  assert(file);
  float row[ScanClusters::featureCount + 1], features[ScanClusters::featureCount];
  int checked = 0;
  while (std::fread(row, sizeof(row), 1, file) == 1) {
    memcpy(features, row, sizeof(features));
    assert(lroundf(ConeNet::evidence(features) * 16) == lroundf(row[ScanClusters::featureCount]));
    ++checked;
  }
  std::fclose(file);
  assert(checked == 200);
  std::printf("Cone network: %d results identical to the training\n", checked);
}
