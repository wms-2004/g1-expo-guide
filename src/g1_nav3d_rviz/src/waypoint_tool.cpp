#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_default_plugins/tools/goal_pose/goal_tool.hpp>
#include <QIcon>

namespace g1_nav3d_rviz {
class WaypointPose : public rviz_default_plugins::tools::GoalTool {
 public:
  WaypointPose() { shortcut_key_ = 'w'; }
  void onInitialize() override {
    rviz_default_plugins::tools::GoalTool::onInitialize();
    setName(QString::fromUtf8("航点方向"));
    setIcon(QIcon::fromTheme("go-next"));
    getPropertyContainer()->subProp("Topic")->setValue("/nav3d/waypoint_pose");
  }
};
}
PLUGINLIB_EXPORT_CLASS(g1_nav3d_rviz::WaypointPose, rviz_common::Tool)
