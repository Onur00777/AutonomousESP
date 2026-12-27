#include "../firmware/LidarReceiver/ControlPacket.h"
#include <cstdio>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

// Debug harness: reply = 56-byte VCU2 + float x, y, yaw (believed pose). Dumps map once the line is ready.
int main(int argc, char** argv) {
#ifdef _WIN32
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  Driver driver;
  LidarScan scan;
  LidarDecoder decoder;
  bool dumped = false;
  int byte;
  while ((byte = std::getchar()) != EOF) {
    if (!decoder.push(uint8_t(byte), scan)) continue;
    uint8_t packet[commandSize];
    encodeCommand(packet, scan.sequence, driver.drive(scan));
    std::fwrite(packet, 1, sizeof(packet), stdout);
    const Pose2D& p = driver.motion().pose;
    float pose[3] = {p.x, p.y, p.yaw};
    std::fwrite(pose, 4, 3, stdout);
    std::fflush(stdout);
    const TrackMap& m = driver.map();
    if ((packet[19] & 0x80) && !dumped && argc > 1) {
      dumped = true;
      FILE* f = std::fopen(argv[1], "w");
      std::fprintf(f, "{\"nodes\":[");
      for (int i = 0; i < m.nodeCount; ++i)
        std::fprintf(f, "%s[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.2f]", i ? "," : "", m.nodes[i].center.x, m.nodes[i].center.y,
                     m.nodes[i].racing.x, m.nodes[i].racing.y, m.nodes[i].halfWidth, m.nodes[i].yaw, m.nodes[i].curvature, m.nodes[i].speed);
      std::fprintf(f, "],\"landmarks\":[");
      for (int i = 0; i < m.landmarkCount; ++i)
        std::fprintf(f, "%s[%.3f,%.3f,%d,%d,%.1f]", i ? "," : "", m.landmarks[i].pos.x, m.landmarks[i].pos.y,
                     m.landmarks[i].side(), m.landmarks[i].obs, m.landmarks[i].firstDist);
      std::fprintf(f, "]}");
      std::fclose(f);
    }
  }
}
