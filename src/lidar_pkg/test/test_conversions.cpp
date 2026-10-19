#include "lidar_pkg/conversions.hpp"
#include <stdexcept>
#include <limits>
#define CHECK(x) if (!(x)) throw std::runtime_error(#x)

static void write_float(std::vector<uint8_t> &data, size_t offset, float value, bool bigendian)
{
    uint32_t bits;
    std::memcpy(&bits, &value, 4);
    for (size_t i = 0; i < 4; ++i) data[offset+i] = uint8_t(bits >> (8 * (bigendian ? 3-i : i)));
}

static sensor_msgs::msg::PointCloud2 raw_cloud(bool bigendian)
{
    sensor_msgs::msg::PointCloud2 out;
    out.header.frame_id = "livox";
    out.header.stamp.sec = 42;
    out.height = 2; out.width = 3; out.point_step = 20; out.row_step = 64;
    out.is_bigendian = bigendian; out.is_dense = false;
    for (size_t i = 0; i < 4; ++i) {
        sensor_msgs::msg::PointField f;
        f.name = std::array<const char *, 4>{{"x", "y", "z", "time"}}[i];
        f.offset = 4*i; f.datatype = 7; f.count = 1; out.fields.push_back(f);
    }
    sensor_msgs::msg::PointField ring;
    ring.name = "ring"; ring.offset = 16; ring.datatype = 4; ring.count = 1; out.fields.push_back(ring);
    out.data.resize(128, 0xA5);
    for (size_t i = 0; i < 6; ++i) {
        const size_t offset = (i/3)*64 + (i%3)*20;
        write_float(out.data, offset, float(i+1), bigendian);
        write_float(out.data, offset+4, .25f, bigendian);
        write_float(out.data, offset+8, -1.f, bigendian);
        write_float(out.data, offset+12, float(i)*.02f, bigendian);
    }
    return out;
}

static void test_invalid_returns()
{
    for (bool bigendian : {false, true}) {
        auto original = raw_cloud(bigendian);
        auto unchanged = original;
        CHECK(lidar_pkg::remove_invalid_xyz(unchanged) == 0);
        CHECK(unchanged == original);  // Organized dimensions and row padding survive.
        auto filtered = original;
        for (int j = 0; j < 3; ++j) write_float(filtered.data, 20+4*j, 0.f, bigendian);
        write_float(filtered.data, 64, std::numeric_limits<float>::quiet_NaN(), bigendian);
        CHECK(lidar_pkg::remove_invalid_xyz(filtered) == 2);
        CHECK(filtered.width == 4 && filtered.height == 1 && filtered.row_step == 80);
        CHECK(filtered.header == original.header && filtered.fields == original.fields);
        CHECK(filtered.point_step == original.point_step && filtered.is_bigendian == bigendian);
        const std::array<size_t, 4> valid_offsets{{0, 40, 84, 104}};
        for (size_t i = 0; i < valid_offsets.size(); ++i)
            CHECK(std::equal(filtered.data.begin()+20*i, filtered.data.begin()+20*(i+1),
                             original.data.begin()+valid_offsets[i]));  // Time/ring/point padding unchanged.
        auto near = raw_cloud(bigendian);
        write_float(near.data, 0, .01f, bigendian);
        CHECK(lidar_pkg::remove_invalid_xyz(near) == 0);  // No extra range cut or lost floor returns.
        auto empty = raw_cloud(bigendian);
        for (size_t i = 0; i < 6; ++i)
            for (int j = 0; j < 3; ++j) write_float(empty.data, (i/3)*64+(i%3)*20+4*j, 0.f, bigendian);
        CHECK(lidar_pkg::remove_invalid_xyz(empty) == 6);
        CHECK(empty.width == 0 && empty.height == 1 && empty.row_step == 0 && empty.data.empty());
        auto truncated = original; truncated.data.resize(30); auto copy = truncated;
        CHECK(lidar_pkg::remove_invalid_xyz(truncated) == 0 && truncated == copy);
    }
}

int main()
{
    test_invalid_returns();
    sensor_msgs::msg::dds_::PointCloud2_ cloud;
    cloud.header().stamp().sec(42);
    cloud.header().stamp().nanosec(123456789);
    cloud.header().frame_id("lidar");
    cloud.width(2); cloud.height(1); cloud.point_step(4); cloud.row_step(8);
    cloud.is_bigendian(true); cloud.is_dense(true);
    sensor_msgs::msg::dds_::PointField_ field;
    field.name("time"); field.offset(0); field.datatype(7); field.count(1);
    cloud.fields().push_back(field);
    cloud.data({1, 2, 3, 4, 5, 6, 7, 8});
    auto pc = lidar_pkg::convert_cloud(cloud);
    auto unknown_layout = *pc;
    CHECK(lidar_pkg::remove_invalid_xyz(unknown_layout) == 0 && unknown_layout == *pc);
    CHECK(pc->header.stamp.sec == 42 && pc->header.stamp.nanosec == 123456789);
    CHECK(pc->header.frame_id == "lidar" && pc->width == 2 && pc->height == 1);
    CHECK(pc->point_step == 4 && pc->row_step == 8 && pc->is_bigendian && pc->is_dense);
    CHECK(pc->fields.size() == 1 && pc->fields[0].name == "time");
    CHECK(pc->fields[0].offset == 0 && pc->fields[0].datatype == 7 && pc->fields[0].count == 1);
    CHECK(pc->data == cloud.data());
    CHECK(lidar_pkg::convert_cloud(cloud, "override")->header.frame_id == "override");
    sensor_msgs::msg::dds_::Imu_ imu;
    imu.header(cloud.header());
    imu.orientation().x(0.1); imu.orientation().y(0.2); imu.orientation().z(0.3); imu.orientation().w(0.4);
    imu.angular_velocity().x(1); imu.angular_velocity().y(2); imu.angular_velocity().z(3);
    imu.linear_acceleration().x(4); imu.linear_acceleration().y(5); imu.linear_acceleration().z(6);
    for (int i = 0; i < 9; ++i) {
        imu.orientation_covariance()[i] = i;
        imu.angular_velocity_covariance()[i] = i + 10;
        imu.linear_acceleration_covariance()[i] = i + 20;
    }
    auto out = lidar_pkg::convert_imu(imu);
    CHECK(out->header == pc->header);
    CHECK(out->orientation.x == 0.1 && out->orientation.y == 0.2 && out->orientation.z == 0.3 && out->orientation.w == 0.4);
    CHECK(out->angular_velocity.x == 1 && out->angular_velocity.y == 2 && out->angular_velocity.z == 3);
    CHECK(out->linear_acceleration.x == 4 && out->linear_acceleration.y == 5 && out->linear_acceleration.z == 6);
    CHECK(out->orientation_covariance == imu.orientation_covariance());
    CHECK(out->angular_velocity_covariance == imu.angular_velocity_covariance());
    CHECK(out->linear_acceleration_covariance == imu.linear_acceleration_covariance());
    CHECK(lidar_pkg::convert_imu(imu, "imu")->header.frame_id == "imu");
}
