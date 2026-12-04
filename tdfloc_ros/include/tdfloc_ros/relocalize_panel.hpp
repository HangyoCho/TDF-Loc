#pragma once

#include <ros/ros.h>
#ifndef Q_MOC_RUN
#include <rviz/panel.h>
#endif
#include <std_msgs/Empty.h>
#include <std_srvs/Trigger.h>

class QPushButton;
class QLabel;
class QSlider;
class QSpinBox;
class QCheckBox;

namespace tdfloc {

class RelocalizePanel : public rviz::Panel {
  Q_OBJECT
public:
  explicit RelocalizePanel(QWidget* parent = nullptr);
  ~RelocalizePanel() override = default;

  void onInitialize() override;

  void load(const rviz::Config& config) override;
  void save(rviz::Config config) const override;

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

  ros::ServiceClient client_;
  ros::Publisher refresh_pub_;
  ros::NodeHandle nh_;
};

}  // namespace tdfloc
