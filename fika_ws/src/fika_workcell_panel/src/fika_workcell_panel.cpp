#include "fika_workcell_panel/fika_workcell_panel.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

#include <QJsonDocument>
#include <QJsonObject>
#include <QDateTime>
#include <QFont>
#include <QGraphicsDropShadowEffect>

namespace fika_workcell_panel
{

FikaWorkcellPanel::FikaWorkcellPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  setupUi();

  // Connect internal signals to thread-safe GUI slots
  connect(this, &FikaWorkcellPanel::stateUpdated,
          this, &FikaWorkcellPanel::handleStateUpdated,
          Qt::QueuedConnection);

  connect(this, &FikaWorkcellPanel::scaleUpdated,
          this, &FikaWorkcellPanel::handleScaleUpdated,
          Qt::QueuedConnection);
}

FikaWorkcellPanel::~FikaWorkcellPanel()
{
}

void FikaWorkcellPanel::setupUi()
{
  // Main Panel Container
  auto * main_layout = new QVBoxLayout(this);
  main_layout->setContentsMargins(12, 12, 12, 12);
  main_layout->setSpacing(10);

  // Modern Dark Glass Container
  auto * container = new QFrame(this);
  container->setObjectName("hudContainer");
  container->setStyleSheet(
    "#hudContainer {"
    "  background: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #111827, stop:1 #0f172a);"
    "  border: 1px solid #334155;"
    "  border-radius: 12px;"
    "}"
  );

  auto * card_layout = new QVBoxLayout(container);
  card_layout->setContentsMargins(14, 14, 14, 14);
  card_layout->setSpacing(10);

  // 1. Header Row
  auto * header_layout = new QHBoxLayout();
  header_layout->setContentsMargins(0, 0, 0, 0);

  auto * title_label = new QLabel("☕ FIKA WORKCELL HUD", container);
  QFont title_font = title_label->font();
  title_font.setPointSize(11);
  title_font.setBold(true);
  title_label->setFont(title_font);
  title_label->setStyleSheet("color: #38bdf8; font-weight: bold;");

  lbl_status_badge_ = new QLabel("READY", container);
  lbl_status_badge_->setStyleSheet(
    "background-color: #065f46; color: #34d399; font-weight: bold; "
    "font-size: 10px; padding: 3px 8px; border-radius: 6px; border: 1px solid #059669;"
  );

  lbl_scale_badge_ = new QLabel("ESP32 HW", container);
  lbl_scale_badge_->setStyleSheet(
    "background-color: #1e293b; color: #38bdf8; font-weight: bold; "
    "font-size: 10px; padding: 3px 8px; border-radius: 6px; border: 1px solid #0284c7;"
  );

  header_layout->addWidget(title_label);
  header_layout->addStretch();
  header_layout->addWidget(lbl_scale_badge_);
  header_layout->addWidget(lbl_status_badge_);
  card_layout->addLayout(header_layout);

  // Divider Line
  auto * line1 = new QFrame(container);
  line1->setFrameShape(QFrame::HLine);
  line1->setStyleSheet("color: #334155;");
  card_layout->addWidget(line1);

  // 2. Stage & Order Row
  auto * stage_card = new QFrame(container);
  stage_card->setStyleSheet(
    "background-color: #1e293b; border-radius: 8px; border: 1px solid #334155; padding: 6px;"
  );
  auto * stage_layout = new QVBoxLayout(stage_card);
  stage_layout->setContentsMargins(8, 6, 8, 6);
  stage_layout->setSpacing(4);

  lbl_stage_ = new QLabel("Stage: System Ready (Idle)", stage_card);
  QFont stage_font = lbl_stage_->font();
  stage_font.setPointSize(10);
  stage_font.setBold(true);
  lbl_stage_->setFont(stage_font);
  lbl_stage_->setStyleSheet("color: #f1f5f9; font-weight: bold; border: none; background: transparent;");
  lbl_stage_->setWordWrap(true);

  lbl_order_info_ = new QLabel("Order: IDLE | Target Dose: 180 ml", stage_card);
  lbl_order_info_->setStyleSheet("color: #94a3b8; font-size: 10px; border: none; background: transparent;");

  stage_layout->addWidget(lbl_stage_);
  stage_layout->addWidget(lbl_order_info_);
  card_layout->addWidget(stage_card);

  // 3. Precision Scale & Coffee Gauge Box
  auto * scale_box = new QFrame(container);
  scale_box->setStyleSheet(
    "background-color: #1e293b; border-radius: 8px; border: 1px solid #334155; padding: 8px;"
  );
  auto * scale_box_layout = new QVBoxLayout(scale_box);
  scale_box_layout->setContentsMargins(8, 6, 8, 6);
  scale_box_layout->setSpacing(6);

  auto * weights_grid = new QGridLayout();
  weights_grid->setContentsMargins(0, 0, 0, 0);

  auto * title_gross = new QLabel("SCALE GROSS", scale_box);
  title_gross->setStyleSheet("color: #94a3b8; font-size: 9px; font-weight: bold; border: none;");
  auto * title_net = new QLabel("COFFEE LIQUID", scale_box);
  title_net->setStyleSheet("color: #f59e0b; font-size: 9px; font-weight: bold; border: none;");

  lbl_gross_val_ = new QLabel("620.0 g", scale_box);
  lbl_gross_val_->setStyleSheet("color: #f8fafc; font-size: 15px; font-weight: bold; border: none;");

  lbl_net_val_ = new QLabel("0.0 g", scale_box);
  lbl_net_val_->setStyleSheet("color: #f59e0b; font-size: 15px; font-weight: bold; border: none;");

  weights_grid->addWidget(title_gross, 0, 0);
  weights_grid->addWidget(title_net, 0, 1);
  weights_grid->addWidget(lbl_gross_val_, 1, 0);
  weights_grid->addWidget(lbl_net_val_, 1, 1);
  scale_box_layout->addLayout(weights_grid);

  // Coffee Level Bar
  bar_coffee_level_ = new QProgressBar(scale_box);
  bar_coffee_level_->setRange(0, 500); // 0g to 500g coffee
  bar_coffee_level_->setValue(0);
  bar_coffee_level_->setTextVisible(true);
  bar_coffee_level_->setFormat("%v / 500 ml coffee");
  bar_coffee_level_->setFixedHeight(16);
  bar_coffee_level_->setStyleSheet(
    "QProgressBar {"
    "  border: 1px solid #475569;"
    "  border-radius: 5px;"
    "  background-color: #0f172a;"
    "  text-align: center;"
    "  color: #f8fafc;"
    "  font-size: 9px;"
    "  font-weight: bold;"
    "}"
    "QProgressBar::chunk {"
    "  background: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #d97706, stop:1 #fbbf24);"
    "  border-radius: 4px;"
    "}"
  );
  scale_box_layout->addWidget(bar_coffee_level_);
  card_layout->addWidget(scale_box);

  // 4. Robot Status Indicators
  auto * robots_box = new QFrame(container);
  robots_box->setStyleSheet("background-color: #1e293b; border-radius: 8px; border: 1px solid #334155; padding: 6px;");
  auto * robots_layout = new QGridLayout(robots_box);
  robots_layout->setContentsMargins(8, 6, 8, 6);
  robots_layout->setSpacing(4);

  lbl_robot_a_ = new QLabel("Robot A (UR10e Kettle): READY", robots_box);
  lbl_robot_a_->setStyleSheet("color: #38bdf8; font-size: 10px; font-weight: bold; border: none;");

  lbl_robot_b_ = new QLabel("Robot B (UR10 Cup): READY", robots_box);
  lbl_robot_b_->setStyleSheet("color: #a78bfa; font-size: 10px; font-weight: bold; border: none;");

  lbl_energy_val_ = new QLabel("Workcell Energy: 0.000 Wh (0 W peak)", robots_box);
  lbl_energy_val_->setStyleSheet("color: #94a3b8; font-size: 9px; border: none;");

  robots_layout->addWidget(lbl_robot_a_, 0, 0);
  robots_layout->addWidget(lbl_robot_b_, 1, 0);
  robots_layout->addWidget(lbl_energy_val_, 2, 0);
  card_layout->addWidget(robots_box);

  // 5. Interactive Action Buttons Row
  auto * btn_layout = new QHBoxLayout();
  btn_layout->setContentsMargins(0, 4, 0, 0);
  btn_layout->setSpacing(6);

  btn_tare_ = new QPushButton("Tare Scale", container);
  btn_tare_->setStyleSheet(
    "QPushButton {"
    "  background-color: #0284c7; color: white; font-weight: bold; font-size: 10px;"
    "  border: none; border-radius: 6px; padding: 6px 10px;"
    "}"
    "QPushButton:hover { background-color: #0369a1; }"
    "QPushButton:pressed { background-color: #075985; }"
  );
  connect(btn_tare_, &QPushButton::clicked, this, &FikaWorkcellPanel::onTareClicked);

  btn_weigh_ = new QPushButton("Weigh Pot", container);
  btn_weigh_->setStyleSheet(
    "QPushButton {"
    "  background-color: #475569; color: white; font-weight: bold; font-size: 10px;"
    "  border: none; border-radius: 6px; padding: 6px 10px;"
    "}"
    "QPushButton:hover { background-color: #334155; }"
    "QPushButton:pressed { background-color: #1e293b; }"
  );
  connect(btn_weigh_, &QPushButton::clicked, this, &FikaWorkcellPanel::onWeighClicked);

  btn_order_180_ = new QPushButton("Pour 180ml", container);
  btn_order_180_->setStyleSheet(
    "QPushButton {"
    "  background-color: #16a34a; color: white; font-weight: bold; font-size: 10px;"
    "  border: none; border-radius: 6px; padding: 6px 10px;"
    "}"
    "QPushButton:hover { background-color: #15803d; }"
    "QPushButton:pressed { background-color: #166534; }"
  );
  connect(btn_order_180_, &QPushButton::clicked, this, &FikaWorkcellPanel::onOrder180Clicked);

  btn_reset_ = new QPushButton("Reset", container);
  btn_reset_->setStyleSheet(
    "QPushButton {"
    "  background-color: #dc2626; color: white; font-weight: bold; font-size: 10px;"
    "  border: none; border-radius: 6px; padding: 6px 8px;"
    "}"
    "QPushButton:hover { background-color: #b91c1c; }"
    "QPushButton:pressed { background-color: #991b1b; }"
  );
  connect(btn_reset_, &QPushButton::clicked, this, &FikaWorkcellPanel::onResetClicked);

  btn_layout->addWidget(btn_tare_);
  btn_layout->addWidget(btn_weigh_);
  btn_layout->addWidget(btn_order_180_);
  btn_layout->addWidget(btn_reset_);
  card_layout->addLayout(btn_layout);

  main_layout->addWidget(container);
}

void FikaWorkcellPanel::onInitialize()
{
  auto raw_node = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  node_ = raw_node;

  if (!node_) {
    return;
  }

  // 1. Process State Subscription
  sub_process_state_ = node_->create_subscription<std_msgs::msg::String>(
    "/fika/process_state", 10,
    [this](const std_msgs::msg::String::SharedPtr msg) {
      this->processStateCallback(msg);
    });

  // 2. High-rate Scale Weight Subscription
  sub_scale_weight_ = node_->create_subscription<std_msgs::msg::Float32>(
    "/fika/scale_weight", 10,
    [this](const std_msgs::msg::Float32::SharedPtr msg) {
      this->scaleWeightCallback(msg);
    });

  // 3. Command Publisher for Interactive Buttons
  pub_hmi_commands_ = node_->create_publisher<std_msgs::msg::String>(
    "/fika/hmi_commands", 10);
}

void FikaWorkcellPanel::processStateCallback(const std_msgs::msg::String::SharedPtr msg)
{
  QJsonDocument doc = QJsonDocument::fromJson(QByteArray(msg->data.c_str()));
  if (!doc.isObject()) {
    return;
  }
  QJsonObject obj = doc.object();

  QString stage = obj.contains("stage") ? obj["stage"].toString() : "System Active";
  QString order_id = obj.contains("order_id") ? obj["order_id"].toString() : "";
  double dose_ml = obj.contains("dose_ml") ? obj["dose_ml"].toDouble() : 180.0;
  double gross_g = obj.contains("kettle_weight_g") ? obj["kettle_weight_g"].toDouble() : current_gross_g_;
  double net_g = obj.contains("net_coffee_g") ? obj["net_coffee_g"].toDouble() : current_net_g_;

  bool kettle_present = obj.contains("kettle_present") ? obj["kettle_present"].toBool() : true;
  bool cup_present = obj.contains("cup_present") ? obj["cup_present"].toBool() : true;
  bool kettle_attached = obj.contains("kettle_attached") ? obj["kettle_attached"].toBool() : false;
  bool cup_attached = obj.contains("cup_attached") ? obj["cup_attached"].toBool() : false;

  double energy_wh = obj.contains("energy_wh") ? obj["energy_wh"].toDouble() : 0.0;
  double power_w = obj.contains("power_w") ? obj["power_w"].toDouble() : 0.0;

  Q_EMIT stateUpdated(stage, order_id, dose_ml, gross_g, net_g,
                      kettle_present, cup_present, kettle_attached, cup_attached,
                      energy_wh, power_w);
}

void FikaWorkcellPanel::scaleWeightCallback(const std_msgs::msg::Float32::SharedPtr msg)
{
  Q_EMIT scaleUpdated(static_cast<double>(msg->data));
}

void FikaWorkcellPanel::handleScaleUpdated(double live_gross_g)
{
  current_gross_g_ = live_gross_g;
  current_net_g_ = std::max(0.0, live_gross_g - 620.0);

  lbl_gross_val_->setText(QString::asprintf("%.1f g", current_gross_g_));
  lbl_net_val_->setText(QString::asprintf("%.1f g", current_net_g_));
  bar_coffee_level_->setValue(static_cast<int>(current_net_g_));
}

void FikaWorkcellPanel::handleStateUpdated(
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
  double power_w)
{
  (void)kettle_present;
  (void)cup_present;

  current_gross_g_ = gross_g;
  current_net_g_ = net_g;

  lbl_stage_->setText(stage.isEmpty() ? "Stage: In Progress" : stage);

  QString order_str = order_id.isEmpty() ? "IDLE" : order_id;
  lbl_order_info_->setText(QString("Order: %1 | Target Dose: %2 ml")
                           .arg(order_str)
                           .arg(static_cast<int>(dose_ml)));

  lbl_gross_val_->setText(QString::asprintf("%.1f g", current_gross_g_));
  lbl_net_val_->setText(QString::asprintf("%.1f g", current_net_g_));
  bar_coffee_level_->setValue(static_cast<int>(current_net_g_));

  // Robot A & B
  lbl_robot_a_->setText(QString("Robot A (UR10e Kettle): %1")
                        .arg(kettle_attached ? "BUSY (Holding Kettle)" : "READY"));
  lbl_robot_a_->setStyleSheet(kettle_attached ? "color: #fbbf24; font-size: 10px; font-weight: bold;"
                                              : "color: #38bdf8; font-size: 10px; font-weight: bold;");

  lbl_robot_b_->setText(QString("Robot B (UR10 Cup): %1")
                        .arg(cup_attached ? "BUSY (Holding Cup)" : "READY"));
  lbl_robot_b_->setStyleSheet(cup_attached ? "color: #fbbf24; font-size: 10px; font-weight: bold;"
                                          : "color: #a78bfa; font-size: 10px; font-weight: bold;");

  lbl_energy_val_->setText(QString::asprintf("Workcell Energy: %.3f Wh (%.0f W peak)", energy_wh, power_w));

  // Status Badge
  if (stage.contains("Pour", Qt::CaseInsensitive)) {
    lbl_status_badge_->setText("POURING");
    lbl_status_badge_->setStyleSheet("background-color: #78350f; color: #fbbf24; font-weight: bold; font-size: 10px; padding: 3px 8px; border-radius: 6px; border: 1px solid #b45309;");
  } else if (kettle_attached || cup_attached) {
    lbl_status_badge_->setText("BUSY");
    lbl_status_badge_->setStyleSheet("background-color: #1e3a8a; color: #60a5fa; font-weight: bold; font-size: 10px; padding: 3px 8px; border-radius: 6px; border: 1px solid #2563eb;");
  } else {
    lbl_status_badge_->setText("READY");
    lbl_status_badge_->setStyleSheet("background-color: #065f46; color: #34d399; font-weight: bold; font-size: 10px; padding: 3px 8px; border-radius: 6px; border: 1px solid #059669;");
  }
}

void FikaWorkcellPanel::publishCommand(const QString & cmd_type, const QString & extra_json)
{
  if (!pub_hmi_commands_) {
    return;
  }
  std_msgs::msg::String msg;
  if (extra_json.isEmpty() || extra_json == "{}") {
    msg.data = QString("{\"type\": \"%1\"}").arg(cmd_type).toStdString();
  } else {
    msg.data = QString("{\"type\": \"%1\", %2}").arg(cmd_type).arg(extra_json).toStdString();
  }
  pub_hmi_commands_->publish(msg);
}

void FikaWorkcellPanel::onTareClicked()
{
  publishCommand("tare_scale");
}

void FikaWorkcellPanel::onWeighClicked()
{
  publishCommand("command", "\"command\": \"WEIGH_POT\", \"robot\": \"robotA\"");
}

void FikaWorkcellPanel::onOrder180Clicked()
{
  publishCommand("submit_order", "\"options\": {\"size\": \"large\", \"mode\": \"default\"}, \"dose_ml\": 180.0");
}

void FikaWorkcellPanel::onResetClicked()
{
  publishCommand("clear_fault");
}

void FikaWorkcellPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
}

void FikaWorkcellPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
}

}  // namespace fika_workcell_panel

PLUGINLIB_EXPORT_CLASS(fika_workcell_panel::FikaWorkcellPanel, rviz_common::Panel)
