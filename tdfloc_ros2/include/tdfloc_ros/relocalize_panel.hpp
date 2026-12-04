#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

class QPushButton;
class QLabel;
class QSlider;
class QSpinBox;
class QCheckBox;

namespace tdfloc {

/**
 * @brief RViz panel: KISS-Matcher relocalize trigger + parameter sliders.
 *
 * Functional parity with the ROS1 panel:
 *  - "Relocalize" button → calls /tdfloc_ros/global_relocalize service
 *  - voxel_size / min_inliers / use_quatro / enable controls
 *  - Slider/checkbox changes are packed into a Float64MultiArray and
 *    published on /kiss_matcher/refresh as [voxel, min_inliers, use_quatro,
 *    enable]; tdfloc_ros subscribes and dispatches OdometryEstimationCallbacks::
 *    on_kiss_matcher_param_update.
 */
class RelocalizePanel : public rviz_common::Panel {
  Q_OBJECT
public:
  explicit RelocalizePanel(QWidget* parent = nullptr);
  ~RelocalizePanel() override = default;

  void onInitialize() override;

  void load(const rviz_common::Config& config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void onRelocalizeClicked();
  void onVoxelSizeChanged(int slider_value);
  void onMinInliersChanged(int v);
  void onUseQuatroToggled(bool checked);
  void onEnableToggled(bool checked);

private:
  void publishRefresh();

  QPushButton* relocalize_button_;
  QLabel* status_label_;
  QSlider* voxel_slider_;
  QLabel* voxel_label_;
  QSpinBox* inliers_spin_;
  QCheckBox* quatro_check_;
  QCheckBox* enable_check_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr refresh_pub_;
};

}  // namespace tdfloc
