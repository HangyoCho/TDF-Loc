#include <tdfloc_ros/relocalize_panel.hpp>

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QPushButton>
#include <QLabel>
#include <QSlider>
#include <QSpinBox>
#include <QCheckBox>
#include <QFrame>

#include <pluginlib/class_list_macros.h>

namespace tdfloc {

namespace {
constexpr int VOXEL_SLIDER_MIN = 5;
constexpr int VOXEL_SLIDER_MAX = 500;
constexpr int VOXEL_SLIDER_INIT = 50;
constexpr double VOXEL_SCALE = 0.01;
}

RelocalizePanel::RelocalizePanel(QWidget* parent)
: rviz::Panel(parent),
  relocalize_button_(nullptr),
  status_label_(nullptr) {
  auto* layout = new QVBoxLayout();

  // Relocalize button
  relocalize_button_ = new QPushButton("Relocalize");
  relocalize_button_->setStyleSheet(
    "QPushButton { background-color: #4CAF50; color: white; font-size: 14px; "
    "padding: 8px; border-radius: 4px; } "
    "QPushButton:hover { background-color: #45a049; } "
    "QPushButton:disabled { background-color: #888888; }");

  status_label_ = new QLabel("Ready");
  status_label_->setAlignment(Qt::AlignCenter);

  layout->addWidget(relocalize_button_);
  layout->addWidget(status_label_);

  auto* sep = new QFrame();
  sep->setFrameShape(QFrame::HLine);
  sep->setFrameShadow(QFrame::Sunken);
  layout->addWidget(sep);

  // voxel_size slider
  auto* voxel_row = new QHBoxLayout();
  voxel_label_ = new QLabel("voxel_size: 0.50 m");
  voxel_slider_ = new QSlider(Qt::Horizontal);
  voxel_slider_->setRange(VOXEL_SLIDER_MIN, VOXEL_SLIDER_MAX);
  voxel_slider_->setValue(VOXEL_SLIDER_INIT);
  voxel_row->addWidget(voxel_label_);
  voxel_row->addWidget(voxel_slider_);
  layout->addLayout(voxel_row);

  // min_inliers
  auto* inliers_row = new QHBoxLayout();
  inliers_row->addWidget(new QLabel("min_inliers"));
  inliers_spin_ = new QSpinBox();
  inliers_spin_->setRange(1, 100);
  inliers_spin_->setValue(5);
  inliers_row->addWidget(inliers_spin_);
  layout->addLayout(inliers_row);

  // checkboxes
  quatro_check_ = new QCheckBox("use_quatro");
  enable_check_ = new QCheckBox("enable");
  enable_check_->setChecked(true);
  layout->addWidget(quatro_check_);
  layout->addWidget(enable_check_);

  setLayout(layout);

  connect(relocalize_button_, &QPushButton::clicked, this, &RelocalizePanel::onRelocalizeClicked);
  connect(voxel_slider_, SIGNAL(valueChanged(int)), this, SLOT(onVoxelSizeChanged(int)));
  connect(inliers_spin_, SIGNAL(valueChanged(int)), this, SLOT(onMinInliersChanged(int)));
  connect(quatro_check_, SIGNAL(toggled(bool)), this, SLOT(onUseQuatroToggled(bool)));
  connect(enable_check_, SIGNAL(toggled(bool)), this, SLOT(onEnableToggled(bool)));
}

void RelocalizePanel::onInitialize() {
  client_ = nh_.serviceClient<std_srvs::Trigger>("/tdfloc_ros/global_relocalize");
  refresh_pub_ = nh_.advertise<std_msgs::Empty>("/kiss_matcher/refresh", 1, true);

  // push initial values
  onVoxelSizeChanged(voxel_slider_->value());
  onMinInliersChanged(inliers_spin_->value());
  onUseQuatroToggled(quatro_check_->isChecked());
  onEnableToggled(enable_check_->isChecked());
}

void RelocalizePanel::onRelocalizeClicked() {
  if (!client_.exists()) {
    status_label_->setText("Service not available");
    status_label_->setStyleSheet("color: red;");
    return;
  }

  relocalize_button_->setEnabled(false);
  status_label_->setText("Running...");
  status_label_->setStyleSheet("color: orange;");

  std_srvs::Trigger srv;
  if (client_.call(srv)) {
    relocalize_button_->setEnabled(true);
    if (srv.response.success) {
      status_label_->setText("Relocalization triggered");
      status_label_->setStyleSheet("color: green;");
    } else {
      status_label_->setText(QString::fromStdString(srv.response.message));
      status_label_->setStyleSheet("color: red;");
    }
  } else {
    relocalize_button_->setEnabled(true);
    status_label_->setText("Service call failed");
    status_label_->setStyleSheet("color: red;");
  }
}

void RelocalizePanel::onVoxelSizeChanged(int slider_value) {
  const double v = slider_value * VOXEL_SCALE;
  voxel_label_->setText(QString::asprintf("voxel_size: %.2f m", v));
  nh_.setParam("/kiss_matcher/voxel_size", v);
  publishRefresh();
}

void RelocalizePanel::onMinInliersChanged(int v) {
  nh_.setParam("/kiss_matcher/min_inliers", v);
  publishRefresh();
}

void RelocalizePanel::onUseQuatroToggled(bool checked) {
  nh_.setParam("/kiss_matcher/use_quatro", checked);
  publishRefresh();
}

void RelocalizePanel::onEnableToggled(bool checked) {
  nh_.setParam("/kiss_matcher/enable", checked);
  publishRefresh();
}

void RelocalizePanel::publishRefresh() {
  if (refresh_pub_) {
    std_msgs::Empty msg;
    refresh_pub_.publish(msg);
  }
}

void RelocalizePanel::load(const rviz::Config& config) {
  rviz::Panel::load(config);
  int slider_v = VOXEL_SLIDER_INIT;
  if (config.mapGetInt("voxel_slider", &slider_v)) voxel_slider_->setValue(slider_v);
  int min_inl = 5;
  if (config.mapGetInt("min_inliers", &min_inl)) inliers_spin_->setValue(min_inl);
  bool use_q = false;
  if (config.mapGetBool("use_quatro", &use_q)) quatro_check_->setChecked(use_q);
  bool enable = true;
  if (config.mapGetBool("enable", &enable)) enable_check_->setChecked(enable);
}

void RelocalizePanel::save(rviz::Config config) const {
  rviz::Panel::save(config);
  config.mapSetValue("voxel_slider", voxel_slider_->value());
  config.mapSetValue("min_inliers", inliers_spin_->value());
  config.mapSetValue("use_quatro", quatro_check_->isChecked());
  config.mapSetValue("enable", enable_check_->isChecked());
}

}  // namespace tdfloc

PLUGINLIB_EXPORT_CLASS(tdfloc::RelocalizePanel, rviz::Panel)
