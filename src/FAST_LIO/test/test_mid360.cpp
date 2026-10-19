#include "preprocess.h"
#include <stdexcept>
#define CHECK(x) if (!(x)) throw std::runtime_error(#x)
int main()
{
    Preprocess pre;
    pre.set(false, MID360, 0.5, 1);
    pre.N_SCANS = 4;
    pre.time_unit = SEC;
    pcl::PointCloud<mid360_ros::Point> points;
    for (int i = 0; i < 20; ++i) {
        mid360_ros::Point p{};
        p.x = 1 + i; p.y = 1; p.z = 0; p.intensity = 10;
        p.time = i * 0.005f; p.ring = i % 4;
        points.push_back(p);
    }
    auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    pcl::toROSMsg(points, *msg);
    PointCloudXYZI::Ptr result(new PointCloudXYZI);
    pre.process(msg, result);
    CHECK(result->size() == 20);
    for (size_t i = 1; i < result->size(); ++i) CHECK((*result)[i].curvature >= (*result)[i-1].curvature);
    CHECK(std::abs(result->back().curvature - 95.0f) < 0.001f);
    for (auto &field : msg->fields) if (field.name == "time") field.name = "missing_time";
    pre.process(msg, result);
    CHECK(result->empty());
}
