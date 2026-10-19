#include "comm/ldq.h"
#include <cassert>

int main() {
  livox_ros::LidarDataQueue queue{};
  assert(!livox_ros::DeInitQueue(nullptr));
  assert(livox_ros::DeInitQueue(&queue));
  for (int i = 0; i < 100; ++i) {
    assert(livox_ros::InitQueue(&queue, 8));
    queue.storage_packet[0].points.resize(100);
    assert(livox_ros::DeInitQueue(&queue));
    assert(queue.storage_packet == nullptr);
    assert(queue.size == 0);
    assert(livox_ros::DeInitQueue(&queue));
  }
}
