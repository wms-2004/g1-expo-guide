#include "lidar_pkg/conversions.hpp"
#include <cstdlib>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/ros2/PointCloud2_.hpp>
#include <unitree/idl/ros2/Imu_.hpp>

class LidarBridge : public rclcpp::Node
{
public:
    LidarBridge() : Node("lidar_bridge")
    {
        const auto interface = declare_parameter<std::string>("network_interface", "");
        const auto domain = declare_parameter<int>("dds_domain_id", 0);
        const auto cloud_topic = declare_parameter<std::string>("dds_cloud_topic", "rt/utlidar/cloud_livox_mid360");
        const auto imu_topic = declare_parameter<std::string>("dds_imu_topic", "rt/utlidar/imu_livox_mid360");
        cloud_frame_ = declare_parameter<std::string>("cloud_frame_id", "");
        imu_frame_ = declare_parameter<std::string>("imu_frame_id", "");
        filter_invalid_ = declare_parameter<bool>("filter_invalid_points", true);
        lidar_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/cloud", rclcpp::SensorDataQoS().keep_last(10));
        imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu", rclcpp::SensorDataQoS().keep_last(100));
        unitree::robot::ChannelFactory::Instance()->Init(domain, interface);
        lidar_sub_ = std::make_shared<unitree::robot::ChannelSubscriber<Cloud>>(cloud_topic);
        imu_sub_ = std::make_shared<unitree::robot::ChannelSubscriber<Imu>>(imu_topic);
        lidar_sub_->InitChannel([this](const void *message) { on_cloud(*static_cast<const Cloud *>(message)); }, 10);
        imu_sub_->InitChannel([this](const void *message) { on_imu(*static_cast<const Imu *>(message)); }, 100);
    }

    ~LidarBridge() override
    {
        lidar_sub_->CloseChannel();
        imu_sub_->CloseChannel();
    }

private:
    using Cloud = sensor_msgs::msg::dds_::PointCloud2_;
    using Imu = sensor_msgs::msg::dds_::Imu_;
    void on_cloud(const Cloud &src)
    {
        auto out = lidar_pkg::convert_cloud(src, cloud_frame_);
        if (filter_invalid_) lidar_pkg::remove_invalid_xyz(*out);
        lidar_pub_->publish(std::move(out));
    }

    void on_imu(const Imu &src)
    {
        imu_pub_->publish(lidar_pkg::convert_imu(src, imu_frame_));
    }

    std::string cloud_frame_, imu_frame_;
    bool filter_invalid_ = true;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    unitree::robot::ChannelSubscriberPtr<Cloud> lidar_sub_;
    unitree::robot::ChannelSubscriberPtr<Imu> imu_sub_;
};

int main(int argc, char **argv)
{
    // The SDK's Cyclone DDS and ROS Cyclone RMW may have incompatible ABIs.
    const char *rmw = std::getenv("RMW_IMPLEMENTATION");
    if (rmw && std::string(rmw) == "rmw_cyclonedds_cpp") {
        std::fprintf(stderr, "lidar_bridge requires RMW_IMPLEMENTATION=rmw_fastrtps_cpp to avoid the SDK Cyclone DDS ABI conflict\n");
        return 1;
    }
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<LidarBridge>());
    } catch (const std::exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("lidar_bridge"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
