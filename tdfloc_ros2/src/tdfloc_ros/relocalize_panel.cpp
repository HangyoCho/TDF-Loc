#include <tdfloc_ros/relocalize_panel.hpp>

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QPushButton>
#include <QLabel>
#include <QSlider>
#include <QSpinBox>
#include <QCheckBox>
#include <QFrame>

#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace tdfloc {

namespace {
constexpr int VOXEL_SLIDER_MIN = 5;
constexpr int VOXEL_SLIDER_MAX = 500;
constexpr int VOXEL_SLIDER_INIT = 50;
constexpr double VOXEL_SCALE = 0.01;
}

RelocalizePanel::RelocalizePanel(QWidget* parent)
: rviz_common::Panel(parent),
  relocalize_button_(nullptr),
  status_label_(nullptr),
  voxel_slider_(nullptr),
  voxel_label_(nullptr),
  inliers_spin_(nullptr),
  quatro_check_(nullptr),
  enable_check_(nullptr) {
  auto* layout = new QVBoxLayout();

  // Relocalize button
  relocalize_button_ = new QPushButton("Relocalize (KISS-Matcher)");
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
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();

  client_ = node_->create_client<std_srvs::srv::Trigger>("/tdfloc_ros/global_relocalize");

  rclcpp::QoS qos(1);
  qos.transient_local();   // latched-equivalent so tdfloc_ros sees the latest values on connect
  refresh_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>("/kiss_matcher/refresh", qos);

  // Push initial values so tdfloc_ros has a defined starting state
  publishRefresh();
}

void RelocalizePanel::onRelocalizeClicked() {
  if (!client_->service_is_ready()) {
    status_label_->setText("Service not available");
    status_label_->setStyleSheet("color: red;");
    return;
  }

  relocalize_button_->setEnabled(false);
  status_label_->setText("Running...");
  status_label_->setStyleSheet("color: orange;");

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  client_->async_send_request(
    request,
    [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
      auto result = future.get();
      QMetaObject::invokeMethod(this, [this, result]() {
        relocalize_button_->setEnabled(true);
        if (result->success) {
          status_label_->setText("Relocalization triggered");
          status_label_->setStyleSheet("color: green;");
        } else {
          status_label_->setText(QString::fromStdString(result->message));
          status_label_->setStyleSheet("color: red;");
        }
      });
    });
}

void RelocalizePanel::onVoxelSizeChanged(int slider_value) {
  const double v = slider_value * VOXEL_SCALE;
  voxel_label_->setText(QString::asprintf("voxel_size: %.2f m", v));
  publishRefresh();
}

void RelocalizePanel::onMinInliersChanged(int /*v*/) { publishRefresh(); }
void RelocalizePanel::onUseQuatroToggled(bool /*checked*/) { publishRefresh(); }
void RelocalizePanel::onEnableToggled(bool /*checked*/) { publishRefresh(); }

void RelocalizePanel::publishRefresh() {
  if (!refresh_pub_) return;

  std_msgs::msg::Float64MultiArray msg;
  msg.data.resize(4);
  msg.data[0] = voxel_slider_->value() * VOXEL_SCALE;       // voxel_size [m]
  msg.data[1] = static_cast<double>(inliers_spin_->value());// min_inliers
  msg.data[2] = quatro_check_->isChecked() ? 1.0 : 0.0;     // use_quatro
  msg.data[3] = enable_check_->isChecked() ? 1.0 : 0.0;     // enable
  refresh_pub_->publish(msg);
}

void RelocalizePanel::load(const rviz_common::Config& config) {
  rviz_common::Panel::load(config);
  int slider_v = VOXEL_SLIDER_INIT;
  if (config.mapGetInt("voxel_slider", &slider_v)) voxel_slider_->setValue(slider_v);
  int min_inl = 5;
  if (config.mapGetInt("min_inliers", &min_inl)) inliers_spin_->setValue(min_inl);
  bool use_q = false;
  if (config.mapGetBool("use_quatro", &use_q)) quatro_check_->setChecked(use_q);
  bool enable = true;
  if (config.mapGetBool("enable", &enable)) enable_check_->setChecked(enable);
}

void RelocalizePanel::save(rviz_common::Config config) const {
  rviz_common::Panel::save(config);
  config.mapSetValue("voxel_slider", voxel_slider_->value());
  config.mapSetValue("min_inliers", inliers_spin_->value());
  config.mapSetValue("use_quatro", quatro_check_->isChecked());
  config.mapSetValue("enable", enable_check_->isChecked());
}

}  // namespace tdfloc

PLUGINLIB_EXPORT_CLASS(tdfloc::RelocalizePanel, rviz_common::Panel)
