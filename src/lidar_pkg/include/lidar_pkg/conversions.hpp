#pragma once
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <unitree/idl/ros2/PointCloud2_.hpp>
#include <unitree/idl/ros2/Imu_.hpp>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace lidar_pkg {
inline float read_xyz_float(const uint8_t *p, bool bigendian)
{
    uint32_t bits = bigendian
        ? (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3])
        : (uint32_t(p[3]) << 24) | (uint32_t(p[2]) << 16) | (uint32_t(p[1]) << 8) | uint32_t(p[0]);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

inline size_t remove_invalid_xyz(sensor_msgs::msg::PointCloud2 &cloud)
{
    // Unitree emits zero placeholders for missing returns. Keep all valid
    // point bytes (including ring/time), and never guess an unknown layout.
    if (cloud.point_step < 4 || !cloud.width || !cloud.height) return 0;
    std::array<uint32_t, 3> offsets{};
    const std::array<const char *, 3> names{{"x", "y", "z"}};
    for (size_t i = 0; i < names.size(); ++i) {
        bool found = false;
        for (const auto &field : cloud.fields) {
            if (field.name == names[i] && field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
                field.count == 1 && field.offset <= cloud.point_step - 4) {
                offsets[i] = field.offset;
                found = true;
                break;
            }
        }
        if (!found) return 0;
    }
    const uint64_t row_bytes = uint64_t(cloud.width) * cloud.point_step;
    if (cloud.row_step < row_bytes || uint64_t(cloud.row_step) * cloud.height > cloud.data.size()) return 0;
    std::vector<uint8_t> clean;
    clean.reserve(size_t(row_bytes * cloud.height));
    size_t removed = 0;
    for (uint32_t row = 0; row < cloud.height; ++row) {
        for (uint32_t col = 0; col < cloud.width; ++col) {
            const auto *p = cloud.data.data() + size_t(row) * cloud.row_step + size_t(col) * cloud.point_step;
            const float x = read_xyz_float(p + offsets[0], cloud.is_bigendian);
            const float y = read_xyz_float(p + offsets[1], cloud.is_bigendian);
            const float z = read_xyz_float(p + offsets[2], cloud.is_bigendian);
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || (x == 0 && y == 0 && z == 0)) {
                ++removed;
                continue;
            }
            clean.insert(clean.end(), p, p + cloud.point_step);
        }
    }
    if (removed) {
        cloud.height = 1;
        cloud.width = uint32_t(clean.size() / cloud.point_step);
        cloud.row_step = uint32_t(clean.size());
        cloud.data = std::move(clean);
    }
    return removed;
}

inline std::unique_ptr<sensor_msgs::msg::PointCloud2> convert_cloud(
    const sensor_msgs::msg::dds_::PointCloud2_ &src, const std::string &frame = "")
{
        auto out = std::make_unique<sensor_msgs::msg::PointCloud2>();
        out->header.stamp.sec = src.header().stamp().sec();
        out->header.stamp.nanosec = src.header().stamp().nanosec();
        out->header.frame_id = frame.empty() ? src.header().frame_id() : frame;
        out->width = src.width();
        out->height = src.height();
        out->is_bigendian = src.is_bigendian();
        out->point_step = src.point_step();
        out->row_step = src.row_step();
        out->is_dense = src.is_dense();
        for (const auto &field : src.fields()) {
            sensor_msgs::msg::PointField f;
            f.name = field.name();
            f.offset = field.offset();
            f.datatype = field.datatype();
            f.count = field.count();
            out->fields.push_back(f);
        }
        out->data = src.data();
    return out;
}
inline std::unique_ptr<sensor_msgs::msg::Imu> convert_imu(
    const sensor_msgs::msg::dds_::Imu_ &src, const std::string &frame = "")
{
        auto out = std::make_unique<sensor_msgs::msg::Imu>();
        out->header.stamp.sec = src.header().stamp().sec();
        out->header.stamp.nanosec = src.header().stamp().nanosec();
        out->header.frame_id = frame.empty() ? src.header().frame_id() : frame;
        out->orientation.x = src.orientation().x();
        out->orientation.y = src.orientation().y();
        out->orientation.z = src.orientation().z();
        out->orientation.w = src.orientation().w();
        out->angular_velocity.x = src.angular_velocity().x();
        out->angular_velocity.y = src.angular_velocity().y();
        out->angular_velocity.z = src.angular_velocity().z();
        out->linear_acceleration.x = src.linear_acceleration().x();
        out->linear_acceleration.y = src.linear_acceleration().y();
        out->linear_acceleration.z = src.linear_acceleration().z();
        out->orientation_covariance = src.orientation_covariance();
        out->angular_velocity_covariance = src.angular_velocity_covariance();
        out->linear_acceleration_covariance = src.linear_acceleration_covariance();
    return out;
}
}  // namespace lidar_pkg
