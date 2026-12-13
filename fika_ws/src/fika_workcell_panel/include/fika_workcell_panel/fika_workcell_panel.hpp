#ifndef FIKA_WORKCELL_PANEL__FIKA_WORKCELL_PANEL_HPP_
#define FIKA_WORKCELL_PANEL__FIKA_WORKCELL_PANEL_HPP_

#include <memory>
#include <string>

#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float32.hpp>

#include <QWidget>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QFrame>

namespace fika_workcell_panel
{

class FikaWorkcellPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit FikaWorkcellPanel(QWidget * parent = nullptr);
  ~FikaWorkcellPanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

Q_SIGNALS:
  void stateUpdated(
    const QString & stage,
    const QString & order_id,
    double dose_ml,
    double gross_g,
    double net_g,
    bool kettle_present,
    bool cup_present,
    bool kettle_attached,
    bool cup_attached,
    double energy_wh,
    double power_w);

  void scaleUpdated(double live_gross_g);

private Q_SLOTS:
  void handleStateUpdated(
    const QString & stage,
    const QString & order_id,
    double dose_ml,
    double gross_g,
    double net_g,
    bool kettle_present,
    bool cup_present,
    bool kettle_attached,
    bool cup_attached,
    double energy_wh,
    double power_w);

  void handleScaleUpdated(double live_gross_g);

  void onTareClicked();
  void onWeighClicked();
  void onOrder180Clicked();
  void onResetClicked();

private:
  void setupUi();
  void publishCommand(const QString & cmd_type, const QString & extra_json = "{}");
  void processStateCallback(const std_msgs::msg::String::SharedPtr msg);
  void scaleWeightCallback(const std_msgs::msg::Float32::SharedPtr msg);

  // ROS 2 Communication
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_process_state_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_scale_weight_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_hmi_commands_;

  // UI Widgets
  QLabel * lbl_status_badge_;
  QLabel * lbl_scale_badge_;
  QLabel * lbl_stage_;
  QLabel * lbl_order_info_;
  QLabel * lbl_gross_val_;
  QLabel * lbl_net_val_;
  QProgressBar * bar_coffee_level_;
  QLabel * lbl_robot_a_;
  QLabel * lbl_robot_b_;
  QLabel * lbl_energy_val_;

  QPushButton * btn_tare_;
  QPushButton * btn_weigh_;
  QPushButton * btn_order_180_;
  QPushButton * btn_reset_;

  double current_gross_g_ {620.0};
  double current_net_g_ {0.0};
};

}  // namespace fika_workcell_panel

#endif  // FIKA_WORKCELL_PANEL__FIKA_WORKCELL_PANEL_HPP_
