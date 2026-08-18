#include "lulugang_gui/mainWindow.hpp"

#include <QGridLayout>
#include <QHBoxLayout>
#include <QGroupBox>
#include <QDoubleValidator>
#include <QEvent>
#include <QKeyEvent>
#include <geometry_msgs/msg/point.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_rendering/render_window.hpp>
#include <QVector3D>
#include <QDebug>
#include <QMetaObject>
#include <rviz_common/tool_manager.hpp>
#include <cmath>

MainWindow::MainWindow(QApplication *app,
                       rviz_common::ros_integration::RosNodeAbstractionIface::WeakPtr rviz_ros_node,
                       QWidget *parent)
    : QMainWindow(parent), app_(app), rviz_ros_node_(rviz_ros_node), mapReceived_(false)
{
    setWindowTitle("LULUGANG Robot Control Panel");
    resize(1440, 900);

    centralWidget_ = new QWidget();
    auto *leftPanel = new QWidget;
    leftPanel->setFixedWidth(300);
    mainLayout_ = new QVBoxLayout(leftPanel);
    mainLayout_->setSpacing(6);
    mainLayout_->setContentsMargins(6, 6, 6, 6);

    initializeRViz();

    setupJoystickControls();
    setupNavControls();
    setupInitPoseControls();

    // ── Frame group ──
    auto *frameGroup = new QGroupBox("Reference Frame");
    auto *frameLayout = new QHBoxLayout(frameGroup);
    frameLineEdit_ = new QLineEdit("map");
    auto *updateFrameButton = new QPushButton("Update");
    connect(updateFrameButton, &QPushButton::clicked, this, &MainWindow::updateFrame);
    frameLayout->addWidget(frameLineEdit_);
    frameLayout->addWidget(updateFrameButton);

    // ── Publisher ──
    auto ros_node = rviz_ros_node_.lock()->get_raw_node();
    cmdVelPublisher_  = ros_node->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    initPosePublisher_= ros_node->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
                            "/initialpose", 10);

    // ── Key timer ──
    keyTimer_ = new QTimer(this);
    keyTimer_->setInterval(80);
    connect(keyTimer_, &QTimer::timeout, this, &MainWindow::onKeyTimerTimeout);

    // ── Main horizontal layout ──
    auto *hLayout = new QHBoxLayout(centralWidget_);
    hLayout->setContentsMargins(0, 0, 0, 0);
    hLayout->setSpacing(0);
    hLayout->addWidget(leftPanel);
    hLayout->addWidget(renderPanel_, 1);
    setCentralWidget(centralWidget_);

    QString frame_id = frameLineEdit_->text();
    manager_->getRootDisplayGroup()->setFixedFrame(frame_id);
    manager_->setFixedFrame(frame_id);

    // ── Displays ──
    setupGridDisplay();
    setupTFDisplay();
    setupMapDisplay();
    setupRobotModelDisplay();
    setupLaserScanDisplay();
    setupGlobalCostmapDisplay();
    setupLocalCostmapDisplay();
    setupPathDisplay();
    setupParticleCloudDisplay();
    setupPoseDisplay();
    setupFootprintDisplay();

    setupLayerToggles();
    setupReconfigurePanel();

    mainLayout_->addWidget(frameGroup);

    mapReceivedIndicator_ = new QLabel("Map: Not Received");
    mapReceivedIndicator_->setStyleSheet("color: #cc4444; font-weight: bold;");
    mainLayout_->addWidget(mapReceivedIndicator_);
    mainLayout_->addStretch();

    setupMapSubscriber();
    setupNavClient();

    app_->installEventFilter(this);
}

MainWindow::~MainWindow() {
    rclcpp::shutdown();
}

QWidget *MainWindow::getParentWindow() { return this; }

rviz_common::PanelDockWidget *MainWindow::addPane(
    const QString &, QWidget *, Qt::DockWidgetArea, bool) { return nullptr; }

void MainWindow::setStatus(const QString &) {}

// ─── RViz Init ───────────────────────────────────────────────────────────────

void MainWindow::initializeRViz() {
    app_->processEvents();
    renderPanel_ = new rviz_common::RenderPanel(centralWidget_);
    app_->processEvents();
    renderPanel_->getRenderWindow()->initialize();

    auto clock = rviz_ros_node_.lock()->get_raw_node()->get_clock();
    manager_ = new rviz_common::VisualizationManager(renderPanel_, rviz_ros_node_, this, clock);
    renderPanel_->initialize(manager_);
    renderPanel_->setMouseTracking(true);
    renderPanel_->setFocusPolicy(Qt::StrongFocus);

    app_->processEvents();
    manager_->initialize();
    manager_->startUpdate();

    manager_->getViewManager()->setCurrentViewControllerType("rviz_default_plugins/Orbit");
    auto *vc = manager_->getViewManager()->getCurrent();
    if (vc) {
        vc->subProp("Distance")->setValue(10.0);
        vc->subProp("Pitch")->setValue(1.5708);
        vc->subProp("Yaw")->setValue(3.14);
        vc->subProp("Focal Point")->setValue(QVariant::fromValue(QVector3D(0, 0, 0)));
        qDebug() << "Orbit view controller initialized successfully.";
    }

    auto *tm = manager_->getToolManager();
    tm->addTool("nav2_rviz_plugins/GoalTool");
    tm->addTool("rviz_default_plugins/SetInitialPose");
    tm->setCurrentTool(tm->addTool("rviz_default_plugins/Interact"));
}

// ─── Displays ────────────────────────────────────────────────────────────────

void MainWindow::setupGridDisplay() {
    grid_ = manager_->createDisplay("rviz_default_plugins/Grid", "Grid", true);
    if (grid_) {
        grid_->subProp("Line Style")->setValue("Lines");
        grid_->subProp("Color")->setValue(QColor(Qt::white));
        grid_->subProp("Reference Frame")->setValue(frameLineEdit_->text());
        qDebug() << "Grid display configured for fixed frame:" << frameLineEdit_->text();
    }
}

void MainWindow::setupTFDisplay() {
    tf_display_ = manager_->createDisplay("rviz_default_plugins/TF", "TF", false);
    if (tf_display_) {
        tf_display_->subProp("Show Axes")->setValue(true);
        tf_display_->subProp("Show Names")->setValue(false);
        qDebug() << "TF display configured with axes and names shown.";
    }
}

void MainWindow::setupMapDisplay() {
    map_display_ = manager_->createDisplay("rviz_default_plugins/Map", "Map", true);
    if (map_display_) {
        map_display_->subProp("Topic")->setValue("/map");
        map_display_->subProp("Alpha")->setValue(1.0);
        map_display_->subProp("Color Scheme")->setValue("map");
        map_display_->subProp("Topic")->subProp("Durability Policy")->setValue("Transient Local");
        qDebug() << "Map display configured for /map topic with fixed frame:" << frameLineEdit_->text();
    }
}

void MainWindow::setupRobotModelDisplay() {
    robot_model_display_ = manager_->createDisplay(
        "rviz_default_plugins/RobotModel", "Robot Model", true);
    if (robot_model_display_) {
        robot_model_display_->subProp("Description Topic")->setValue("/robot_description");
        robot_model_display_->subProp("TF Prefix")->setValue("");
        qDebug() << "RobotModel display configured for /robot_description topic.";
    }
}

void MainWindow::setupLaserScanDisplay() {
    laser_scan_display_ = manager_->createDisplay(
        "rviz_default_plugins/LaserScan", "LaserScan", true);
    if (laser_scan_display_) {
        laser_scan_display_->subProp("Topic")->setValue("/scan");
        laser_scan_display_->subProp("Size (m)")->setValue(0.05);
        laser_scan_display_->subProp("Color")->setValue(QColor(Qt::green));
        qDebug() << "LaserScan display configured successfully for /scan.";
    }
}

void MainWindow::setupGlobalCostmapDisplay() {
    global_costmap_display_ = manager_->createDisplay(
        "rviz_default_plugins/Map", "Global Costmap", true);
    if (global_costmap_display_) {
        global_costmap_display_->subProp("Topic")->setValue("/global_costmap/costmap");
        global_costmap_display_->subProp("Alpha")->setValue(0.5);
        global_costmap_display_->subProp("Color Scheme")->setValue("costmap");
    }
}

void MainWindow::setupLocalCostmapDisplay() {
    local_costmap_display_ = manager_->createDisplay(
        "rviz_default_plugins/Map", "Local Costmap", true);
    if (local_costmap_display_) {
        local_costmap_display_->subProp("Topic")->setValue("/local_costmap/costmap");
        local_costmap_display_->subProp("Alpha")->setValue(0.5);
        local_costmap_display_->subProp("Color Scheme")->setValue("costmap");
    }
}

void MainWindow::setupPathDisplay() {
    global_path_display_ = manager_->createDisplay(
        "rviz_default_plugins/Path", "Global Path", true);
    if (global_path_display_) {
        global_path_display_->subProp("Topic")->setValue("/plan");
        global_path_display_->subProp("Color")->setValue(QColor(0, 200, 255));
        global_path_display_->subProp("Line Width")->setValue(0.03);
    }

    local_path_display_ = manager_->createDisplay(
        "rviz_default_plugins/Path", "Local Path", true);
    if (local_path_display_) {
        local_path_display_->subProp("Topic")->setValue("/local_plan");
        local_path_display_->subProp("Color")->setValue(QColor(255, 180, 0));
        local_path_display_->subProp("Line Width")->setValue(0.03);
    }
}

void MainWindow::setupParticleCloudDisplay() {
    particle_cloud_display_ = manager_->createDisplay(
        "rviz_default_plugins/PoseArray", "Particle Cloud", true);
    if (particle_cloud_display_) {
        particle_cloud_display_->subProp("Topic")->setValue("/particle_cloud");
        particle_cloud_display_->subProp("Color")->setValue(QColor(255, 100, 100));
        particle_cloud_display_->subProp("Shape")->setValue("Arrow (Flat)");
        particle_cloud_display_->subProp("Arrow Length")->setValue(0.1);
    }
}

void MainWindow::setupPoseDisplay() {
    pose_display_ = manager_->createDisplay(
        "rviz_default_plugins/Pose", "AMCL Pose", true);
    if (pose_display_) {
        pose_display_->subProp("Topic")->setValue("/amcl_pose");
        pose_display_->subProp("Color")->setValue(QColor(255, 80, 255));
        pose_display_->subProp("Shape")->setValue("Arrow");
        pose_display_->subProp("Shaft Length")->setValue(0.4);
        pose_display_->subProp("Head Length")->setValue(0.15);
    }
}

void MainWindow::setupFootprintDisplay() {
    footprint_display_ = manager_->createDisplay(
        "rviz_default_plugins/Polygon", "Footprint", true);
    if (footprint_display_) {
        footprint_display_->subProp("Topic")->setValue("/local_costmap/published_footprint");
        footprint_display_->subProp("Color")->setValue(QColor(0, 255, 0));
        qDebug() << "Footprint display configured for /local_costmap/published_footprint.";
    }
}

// ─── Manual Control ──────────────────────────────────────────────────────────

void MainWindow::setupJoystickControls() {
    auto *group = new QGroupBox("Mecanum Control  (WASD / QE / Space)");
    auto *vlay  = new QVBoxLayout(group);
    vlay->setSpacing(4);

    // ── 3×3 Mecanum grid ──
    // [↖ FwdL] [▲ Fwd ] [↗ FwdR]
    // [◄ SlfL] [■ Stop] [► SlfR]
    // [↙ BwdL] [▼ Bwd ] [↘ BwdR]
    auto *grid = new QGridLayout;
    grid->setSpacing(3);

    fwdLeftButton_    = new QPushButton("↖");
    forwardButton_    = new QPushButton("▲");
    fwdRightButton_   = new QPushButton("↗");
    strafeLeftButton_ = new QPushButton("◄");
    stopButton_       = new QPushButton("■");
    strafeRightButton_= new QPushButton("►");
    bwdLeftButton_    = new QPushButton("↙");
    backwardButton_   = new QPushButton("▼");
    bwdRightButton_   = new QPushButton("↘");

    stopButton_->setStyleSheet(
        "background-color: #993333; color: white; font-weight: bold;");
    // ปุ่มทแยงสีจางกว่าเพื่อบ่งบอกว่าเป็น diagonal
    for (auto *b : {fwdLeftButton_, fwdRightButton_, bwdLeftButton_, bwdRightButton_})
        b->setStyleSheet("color: #aaaaaa;");

    grid->addWidget(fwdLeftButton_,    0, 0);
    grid->addWidget(forwardButton_,    0, 1);
    grid->addWidget(fwdRightButton_,   0, 2);
    grid->addWidget(strafeLeftButton_, 1, 0);
    grid->addWidget(stopButton_,       1, 1);
    grid->addWidget(strafeRightButton_,1, 2);
    grid->addWidget(bwdLeftButton_,    2, 0);
    grid->addWidget(backwardButton_,   2, 1);
    grid->addWidget(bwdRightButton_,   2, 2);
    vlay->addLayout(grid);

    // ── Turn row ──
    rotateLeftButton_  = new QPushButton("↺ Turn L");
    rotateRightButton_ = new QPushButton("Turn R ↻");
    auto *turnRow = new QHBoxLayout;
    turnRow->addWidget(rotateLeftButton_);
    turnRow->addWidget(rotateRightButton_);
    vlay->addLayout(turnRow);

    // ── Speed ──
    auto *speedRow = new QHBoxLayout;
    speedRow->addWidget(new QLabel("Lin:"));
    linearSpeedSpin_ = new QDoubleSpinBox;
    linearSpeedSpin_->setRange(0.05, 1.5);
    linearSpeedSpin_->setSingleStep(0.05);
    linearSpeedSpin_->setValue(0.22);
    linearSpeedSpin_->setSuffix(" m/s");
    linearSpeedSpin_->setDecimals(2);
    speedRow->addWidget(linearSpeedSpin_);

    speedRow->addWidget(new QLabel("Ang:"));
    angularSpeedSpin_ = new QDoubleSpinBox;
    angularSpeedSpin_->setRange(0.1, 3.0);
    angularSpeedSpin_->setSingleStep(0.1);
    angularSpeedSpin_->setValue(0.8);
    angularSpeedSpin_->setSuffix(" r/s");
    angularSpeedSpin_->setDecimals(1);
    speedRow->addWidget(angularSpeedSpin_);
    vlay->addLayout(speedRow);

    mainLayout_->addWidget(group);

    // ── Wire buttons ──
    auto sendStop = [this]() {
        currentTwist_ = geometry_msgs::msg::Twist();
        sendJoystickCommand();
    };

    struct Cmd { double vx, vy, wz; };
    auto wire = [&](QPushButton *btn, Cmd cmd) {
        connect(btn, &QPushButton::pressed, this, [this, cmd]() {
            double l = linearSpeedSpin_->value();
            double a = angularSpeedSpin_->value();
            currentTwist_.linear.x  = cmd.vx * l;
            currentTwist_.linear.y  = cmd.vy * l;
            currentTwist_.angular.z = cmd.wz * a;
            sendJoystickCommand();
        });
        connect(btn, &QPushButton::released, this, sendStop);
    };

    wire(forwardButton_,     { 1,  0,  0});
    wire(backwardButton_,    {-1,  0,  0});
    wire(strafeLeftButton_,  { 0,  1,  0});   // linear.y = + → strafe ซ้าย
    wire(strafeRightButton_, { 0, -1,  0});   // linear.y = − → strafe ขวา
    wire(rotateLeftButton_,  { 0,  0,  1});
    wire(rotateRightButton_, { 0,  0, -1});
    wire(fwdLeftButton_,     { 1,  1,  0});   // ↖ diagonal
    wire(fwdRightButton_,    { 1, -1,  0});   // ↗ diagonal
    wire(bwdLeftButton_,     {-1,  1,  0});   // ↙ diagonal
    wire(bwdRightButton_,    {-1, -1,  0});   // ↘ diagonal
    connect(stopButton_, &QPushButton::pressed, this, sendStop);
}

void MainWindow::sendJoystickCommand() {
    cmdVelPublisher_->publish(currentTwist_);
}

void MainWindow::onKeyTimerTimeout() {
    sendJoystickCommand();
}

bool MainWindow::eventFilter(QObject *obj, QEvent *event) {
    if (event->type() == QEvent::KeyPress) {
        auto *ke = static_cast<QKeyEvent *>(event);
        if (ke->isAutoRepeat()) return false;
        double l = linearSpeedSpin_->value();
        double a = angularSpeedSpin_->value();
        bool handled = true;
        switch (ke->key()) {
            case Qt::Key_W: currentTwist_.linear.x  =  l; currentTwist_.linear.y  = 0; currentTwist_.angular.z = 0; break;
            case Qt::Key_S: currentTwist_.linear.x  = -l; currentTwist_.linear.y  = 0; currentTwist_.angular.z = 0; break;
            case Qt::Key_Q: currentTwist_.linear.y  =  l; currentTwist_.linear.x  = 0; currentTwist_.angular.z = 0; break;
            case Qt::Key_E: currentTwist_.linear.y  = -l; currentTwist_.linear.x  = 0; currentTwist_.angular.z = 0; break;
            case Qt::Key_A: currentTwist_.angular.z =  a; currentTwist_.linear.x  = 0; currentTwist_.linear.y  = 0; break;
            case Qt::Key_D: currentTwist_.angular.z = -a; currentTwist_.linear.x  = 0; currentTwist_.linear.y  = 0; break;
            case Qt::Key_Space: currentTwist_ = geometry_msgs::msg::Twist(); break;
            default: handled = false; break;
        }
        if (handled) { keyTimer_->start(); return true; }
    }
    if (event->type() == QEvent::KeyRelease) {
        auto *ke = static_cast<QKeyEvent *>(event);
        if (ke->isAutoRepeat()) return false;
        bool motion = (ke->key() == Qt::Key_W || ke->key() == Qt::Key_S ||
                       ke->key() == Qt::Key_A || ke->key() == Qt::Key_D ||
                       ke->key() == Qt::Key_Q || ke->key() == Qt::Key_E);
        if (motion) {
            currentTwist_ = geometry_msgs::msg::Twist();
            keyTimer_->stop();
            sendJoystickCommand();
            return true;
        }
    }
    return QMainWindow::eventFilter(obj, event);
}

// ─── Nav2 Controls ───────────────────────────────────────────────────────────

void MainWindow::setupNavControls() {
    auto *group = new QGroupBox("Navigate to Pose");
    auto *vlay  = new QVBoxLayout(group);
    vlay->setSpacing(4);

    auto *row1 = new QHBoxLayout;
    row1->addWidget(new QLabel("X:"));
    goalXInput_ = new QLineEdit("0.0");
    goalXInput_->setValidator(new QDoubleValidator(-999, 999, 3, this));
    row1->addWidget(goalXInput_);
    row1->addWidget(new QLabel("Y:"));
    goalYInput_ = new QLineEdit("0.0");
    goalYInput_->setValidator(new QDoubleValidator(-999, 999, 3, this));
    row1->addWidget(goalYInput_);
    row1->addWidget(new QLabel("Yaw°:"));
    goalYawInput_ = new QLineEdit("0.0");
    goalYawInput_->setValidator(new QDoubleValidator(-360, 360, 1, this));
    row1->addWidget(goalYawInput_);
    vlay->addLayout(row1);

    auto *row2 = new QHBoxLayout;
    goButton_        = new QPushButton("Go");
    cancelNavButton_ = new QPushButton("Cancel");
    row2->addWidget(goButton_);
    row2->addWidget(cancelNavButton_);
    vlay->addLayout(row2);

    auto *row3 = new QHBoxLayout;
    navGoalToolButton_ = new QPushButton("📍 Pick Goal");
    interactToolButton_= new QPushButton("🖱 Interact");
    row3->addWidget(navGoalToolButton_);
    row3->addWidget(interactToolButton_);
    vlay->addLayout(row3);

    navStatusLabel_ = new QLabel("Status: Idle");
    navStatusLabel_->setStyleSheet("color: #aaaaaa;");
    vlay->addWidget(navStatusLabel_);

    mainLayout_->addWidget(group);

    connect(goButton_,          &QPushButton::clicked, this, &MainWindow::sendNavGoal);
    connect(cancelNavButton_,   &QPushButton::clicked, this, &MainWindow::cancelNavGoal);
    connect(navGoalToolButton_, &QPushButton::clicked, this, &MainWindow::switchToNavGoalTool);
    connect(interactToolButton_,&QPushButton::clicked, this, &MainWindow::switchToInteractTool);
}

void MainWindow::setupNavClient() {
    auto ros_node = rviz_ros_node_.lock()->get_raw_node();
    navClient_ = rclcpp_action::create_client<NavToPose>(ros_node, "navigate_to_pose");
}

void MainWindow::switchToNavGoalTool() {
    auto *tm = manager_->getToolManager();
    for (int i = 0; i < tm->numTools(); ++i) {
        if (QString(tm->getTool(i)->getClassId()).contains("GoalTool")) {
            tm->setCurrentTool(tm->getTool(i));
            return;
        }
    }
}

void MainWindow::switchToInteractTool() {
    auto *tm = manager_->getToolManager();
    for (int i = 0; i < tm->numTools(); ++i) {
        if (QString(tm->getTool(i)->getClassId()).contains("Interact")) {
            tm->setCurrentTool(tm->getTool(i));
            return;
        }
    }
}

void MainWindow::sendNavGoal() {
    if (!navClient_ || !navClient_->action_server_is_ready()) {
        updateNavStatus("Nav2 not ready", "#ff6666");
        return;
    }

    double x   = goalXInput_->text().toDouble();
    double y   = goalYInput_->text().toDouble();
    double yaw = goalYawInput_->text().toDouble() * M_PI / 180.0;

    auto goal = NavToPose::Goal{};
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp    = rviz_ros_node_.lock()->get_raw_node()->now();
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
    goal.pose.pose.orientation.w = std::cos(yaw / 2.0);

    auto opts = rclcpp_action::Client<NavToPose>::SendGoalOptions{};
    opts.goal_response_callback = [this](const NavGoalHandle::SharedPtr &handle) {
        if (!handle) {
            QMetaObject::invokeMethod(this, [this]() {
                updateNavStatus("Goal rejected", "#ff6666");
            }, Qt::QueuedConnection);
        } else {
            navGoalHandle_ = handle;
            QMetaObject::invokeMethod(this, [this]() {
                updateNavStatus("Navigating…", "#66aaff");
            }, Qt::QueuedConnection);
        }
    };
    opts.feedback_callback = [this](NavGoalHandle::SharedPtr,
                                    const std::shared_ptr<const NavToPose::Feedback> fb) {
        double dist = fb->distance_remaining;
        QMetaObject::invokeMethod(this, [this, dist]() {
            updateNavStatus(QString("Remaining: %1 m").arg(dist, 0, 'f', 2), "#66aaff");
        }, Qt::QueuedConnection);
    };
    opts.result_callback = [this](const NavGoalHandle::WrappedResult &result) {
        navGoalHandle_ = nullptr;  // clear ทันที — ป้องกัน cancel goal ที่จบแล้วใน closeEvent
        QString msg;
        QString color;
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED: msg = "Arrived!";   color = "#44cc44"; break;
            case rclcpp_action::ResultCode::CANCELED:  msg = "Canceled";   color = "#ffaa44"; break;
            default:                                   msg = "Failed";     color = "#ff6666"; break;
        }
        QMetaObject::invokeMethod(this, [this, msg, color]() {
            updateNavStatus(msg, color);
        }, Qt::QueuedConnection);
    };

    navClient_->async_send_goal(goal, opts);
    updateNavStatus("Sending goal…", "#aaaaff");
}

void MainWindow::cancelNavGoal() {
    if (navGoalHandle_) {
        navClient_->async_cancel_goal(navGoalHandle_);
        updateNavStatus("Canceling…", "#ffaa44");
    }
}

void MainWindow::updateNavStatus(const QString &text, const QString &color) {
    navStatusLabel_->setText("Status: " + text);
    navStatusLabel_->setStyleSheet(QString("color: %1;").arg(color));
}

// ─── Initial Pose Controls ───────────────────────────────────────────────────

void MainWindow::setupInitPoseControls() {
    auto *group = new QGroupBox("Set Initial Pose");
    auto *vlay  = new QVBoxLayout(group);
    vlay->setSpacing(4);

    auto *row1 = new QHBoxLayout;
    row1->addWidget(new QLabel("X:"));
    initPoseXInput_ = new QLineEdit("0.0");
    initPoseXInput_->setValidator(new QDoubleValidator(-999, 999, 3, this));
    row1->addWidget(initPoseXInput_);
    row1->addWidget(new QLabel("Y:"));
    initPoseYInput_ = new QLineEdit("0.0");
    initPoseYInput_->setValidator(new QDoubleValidator(-999, 999, 3, this));
    row1->addWidget(initPoseYInput_);
    row1->addWidget(new QLabel("Yaw°:"));
    initPoseYawInput_ = new QLineEdit("0.0");
    initPoseYawInput_->setValidator(new QDoubleValidator(-360, 360, 1, this));
    row1->addWidget(initPoseYawInput_);
    vlay->addLayout(row1);

    auto *row2 = new QHBoxLayout;
    setInitPoseButton_  = new QPushButton("Set Pose");
    initPoseToolButton_ = new QPushButton("📍 Pick on Map");
    row2->addWidget(setInitPoseButton_);
    row2->addWidget(initPoseToolButton_);
    vlay->addLayout(row2);

    mainLayout_->addWidget(group);

    connect(setInitPoseButton_,  &QPushButton::clicked, this, &MainWindow::sendInitialPose);
    connect(initPoseToolButton_, &QPushButton::clicked, this, &MainWindow::switchToInitialPoseTool);
}

void MainWindow::switchToInitialPoseTool() {
    auto *tm = manager_->getToolManager();
    for (int i = 0; i < tm->numTools(); ++i) {
        if (QString(tm->getTool(i)->getClassId()).contains("InitialPose") ||
            QString(tm->getTool(i)->getClassId()).contains("SetInitialPose")) {
            tm->setCurrentTool(tm->getTool(i));
            return;
        }
    }
}

void MainWindow::sendInitialPose() {
    double x   = initPoseXInput_->text().toDouble();
    double y   = initPoseYInput_->text().toDouble();
    double yaw = initPoseYawInput_->text().toDouble() * M_PI / 180.0;

    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.frame_id = "map";
    msg.header.stamp    = rviz_ros_node_.lock()->get_raw_node()->now();
    msg.pose.pose.position.x    = x;
    msg.pose.pose.position.y    = y;
    msg.pose.pose.orientation.z = std::sin(yaw / 2.0);
    msg.pose.pose.orientation.w = std::cos(yaw / 2.0);
    msg.pose.covariance[0]  = 0.25;
    msg.pose.covariance[7]  = 0.25;
    msg.pose.covariance[35] = 0.0685;
    initPosePublisher_->publish(msg);
}

// ─── Frame Update ────────────────────────────────────────────────────────────

void MainWindow::updateFrame() {
    QString frame_id = frameLineEdit_->text();
    if (grid_) grid_->subProp("Reference Frame")->setValue(frame_id);
    if (manager_ && manager_->getFrameManager()) {
        manager_->setFixedFrame(frame_id);
        manager_->getRootDisplayGroup()->setFixedFrame(frame_id);
    }
}

// ─── Map Subscriber ──────────────────────────────────────────────────────────

void MainWindow::setupMapSubscriber() {
    auto node = rviz_ros_node_.lock()->get_raw_node();
    mapSubscriber_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", 10,
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr) {
            mapReceived_ = true;
            QMetaObject::invokeMethod(this, [this]() {
                updateMapReceivedIndicator(true);
            }, Qt::QueuedConnection);
        });
}

void MainWindow::updateMapReceivedIndicator(bool received) {
    if (received) {
        mapReceivedIndicator_->setText("Map: Received");
        mapReceivedIndicator_->setStyleSheet("color: #44cc44; font-weight: bold;");
    } else {
        mapReceivedIndicator_->setText("Map: Not Received");
        mapReceivedIndicator_->setStyleSheet("color: #cc4444; font-weight: bold;");
    }
}

// ─── Layer Toggles ───────────────────────────────────────────────────────────

void MainWindow::setupLayerToggles() {
    auto *group = new QGroupBox("Layers");
    auto *grid  = new QGridLayout(group);
    grid->setSpacing(2);

    auto makeToggle = [&](const QString &label, rviz_common::Display *display,
                          bool defaultOn, int row, int col) {
        auto *cb = new QCheckBox(label);
        cb->setChecked(defaultOn);
        if (display) {
            display->setEnabled(defaultOn);
            connect(cb, &QCheckBox::toggled, this,
                [this, display](bool checked) { toggleDisplay(display, checked); });
        } else {
            cb->setEnabled(false);
        }
        grid->addWidget(cb, row, col);
    };

    makeToggle("Map",            map_display_,            true,  0, 0);
    makeToggle("Robot Model",    robot_model_display_,    true,  0, 1);
    makeToggle("LaserScan",      laser_scan_display_,     true,  1, 0);
    makeToggle("TF",             tf_display_,             false, 1, 1);
    makeToggle("Global Costmap", global_costmap_display_, true,  2, 0);
    makeToggle("Local Costmap",  local_costmap_display_,  true,  2, 1);
    makeToggle("Global Plan",    global_path_display_,    true,  3, 0);
    makeToggle("Local Plan",     local_path_display_,     true,  3, 1);
    makeToggle("Particles",      particle_cloud_display_, true,  4, 0);
    makeToggle("AMCL Pose",      pose_display_,           true,  4, 1);
    makeToggle("Footprint",      footprint_display_,      true,  5, 0);

    mainLayout_->addWidget(group);
}

void MainWindow::toggleDisplay(rviz_common::Display *display, bool visible) {
    if (display) display->setEnabled(visible);
}

// ─── Close ───────────────────────────────────────────────────────────────────

void MainWindow::closeEvent(QCloseEvent *event) {
    if (navGoalHandle_) {
        try { navClient_->async_cancel_goal(navGoalHandle_); } catch (...) {}
        navGoalHandle_ = nullptr;
    }
    ++paramLoadGen_;
    paramClient_.reset();
    if (paramExecutor_) paramExecutor_->cancel();
    if (paramExecThread_.joinable()) paramExecThread_.join();
    rclcpp::shutdown();
    event->accept();
}

// ─── Dynamic Reconfigure Panel ───────────────────────────────────────────────

void MainWindow::setupReconfigurePanel() {
    paramNode_     = std::make_shared<rclcpp::Node>("reconfig_panel");
    paramExecutor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    paramExecutor_->add_node(paramNode_);
    paramExecThread_ = std::thread([this]() { paramExecutor_->spin(); });

    reconfigDock_ = new QDockWidget("Dynamic Reconfigure", this);
    reconfigDock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    reconfigDock_->setFeatures(QDockWidget::DockWidgetMovable |
                               QDockWidget::DockWidgetClosable |
                               QDockWidget::DockWidgetFloatable);

    auto *container = new QWidget;
    auto *vlay = new QVBoxLayout(container);
    vlay->setSpacing(4);
    vlay->setContentsMargins(6, 6, 6, 6);

    auto *nodeRow = new QHBoxLayout;
    nodeRow->addWidget(new QLabel("Node:"));
    nodeSelector_ = new QComboBox;
    nodeSelector_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    nodeRow->addWidget(nodeSelector_, 1);
    auto *refreshBtn = new QPushButton("↻");
    refreshBtn->setFixedWidth(32);
    refreshBtn->setToolTip("Refresh node list");
    nodeRow->addWidget(refreshBtn);
    vlay->addLayout(nodeRow);

    paramTree_ = new QTreeWidget;
    paramTree_->setHeaderLabels({"Parameter", "Value"});
    paramTree_->header()->setSectionResizeMode(0, QHeaderView::Interactive);
    paramTree_->header()->setSectionResizeMode(1, QHeaderView::Stretch);
    paramTree_->setColumnWidth(0, 220);
    paramTree_->setAlternatingRowColors(true);
    paramTree_->setEditTriggers(QAbstractItemView::DoubleClicked |
                                QAbstractItemView::EditKeyPressed);
    vlay->addWidget(paramTree_, 1);

    container->setLayout(vlay);
    reconfigDock_->setWidget(container);

    addDockWidget(Qt::RightDockWidgetArea, reconfigDock_);
    reconfigDock_->setMinimumWidth(320);

    auto *viewMenu = menuBar()->addMenu("View");
    viewMenu->addAction(reconfigDock_->toggleViewAction());

    connect(refreshBtn, &QPushButton::clicked, this, &MainWindow::onRefreshNodes);
    connect(nodeSelector_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &MainWindow::onNodeChanged);
    connect(paramTree_, &QTreeWidget::itemChanged,
            this, &MainWindow::onParamItemChanged);

    onRefreshNodes();
}

void MainWindow::onRefreshNodes() {
    auto mainNode = rviz_ros_node_.lock()->get_raw_node();
    auto names = mainNode->get_node_names();

    nodeSelector_->blockSignals(true);
    QString prev = nodeSelector_->currentText();
    nodeSelector_->clear();
    for (const auto &name : names)
        nodeSelector_->addItem(QString::fromStdString(name));
    int idx = nodeSelector_->findText(prev);
    nodeSelector_->setCurrentIndex(idx >= 0 ? idx : 0);
    nodeSelector_->blockSignals(false);

    if (nodeSelector_->count() > 0)
        onNodeChanged(nodeSelector_->currentIndex());
}

void MainWindow::onNodeChanged(int index) {
    if (index < 0 || index >= nodeSelector_->count()) return;
    QString nodeName = nodeSelector_->currentText();
    if (nodeName == currentParamNode_) return;
    loadNodeParams(nodeName);
}

void MainWindow::loadNodeParams(const QString &nodeName) {
    currentParamNode_ = nodeName;
    paramTree_->blockSignals(true);
    paramTree_->clear();
    paramTree_->blockSignals(false);

    uint64_t gen = ++paramLoadGen_;

    paramClient_ = std::make_shared<rclcpp::AsyncParametersClient>(
        paramNode_, nodeName.toStdString());
    auto client = paramClient_;

    std::thread([this, client, nodeName, gen]() {
        if (!client->wait_for_service(std::chrono::milliseconds(800))) {
            if (gen != paramLoadGen_) return;
            QMetaObject::invokeMethod(this, [this]() {
                paramTree_->clear();
                auto *item = new QTreeWidgetItem(paramTree_);
                item->setText(0, "(no parameter service)");
                item->setForeground(0, QBrush(QColor(150, 150, 150)));
                item->setFlags(item->flags() & ~Qt::ItemIsEditable);
            }, Qt::QueuedConnection);
            return;
        }

        auto list_future = client->list_parameters({}, 10);
        while (list_future.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
            if (gen != paramLoadGen_ || !rclcpp::ok()) return;
        }

        auto param_names = list_future.get().names;
        if (param_names.empty() || gen != paramLoadGen_) return;

        auto get_future = client->get_parameters(param_names);
        while (get_future.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
            if (gen != paramLoadGen_ || !rclcpp::ok()) return;
        }

        auto params = get_future.get();
        if (gen != paramLoadGen_) return;

        QMetaObject::invokeMethod(this, [this, param_names, params, nodeName]() {
            populateParamTree(param_names, params, nodeName);
        }, Qt::QueuedConnection);
    }).detach();
}

void MainWindow::populateParamTree(const std::vector<std::string> &,
                                   const std::vector<rclcpp::Parameter> &params,
                                   const QString &nodeName)
{
    paramTree_->blockSignals(true);
    paramTree_->clear();

    for (const auto &p : params) {
        auto *item = new QTreeWidgetItem(paramTree_);
        item->setText(0, QString::fromStdString(p.get_name()));

        auto type = p.get_type();
        QString valStr;
        bool editable = true;

        switch (type) {
            case rclcpp::ParameterType::PARAMETER_BOOL:
                valStr = p.as_bool() ? "true" : "false";
                break;
            case rclcpp::ParameterType::PARAMETER_INTEGER:
                valStr = QString::number(p.as_int());
                break;
            case rclcpp::ParameterType::PARAMETER_DOUBLE:
                valStr = QString::number(p.as_double(), 'g', 8);
                break;
            case rclcpp::ParameterType::PARAMETER_STRING:
                valStr = QString::fromStdString(p.as_string());
                break;
            default:
                valStr = QString::fromStdString(p.value_to_string());
                editable = false;
                break;
        }

        item->setText(1, valStr);
        item->setData(0, Qt::UserRole,     static_cast<int>(type));
        item->setData(0, Qt::UserRole + 1, nodeName);

        Qt::ItemFlags flags = Qt::ItemIsEnabled | Qt::ItemIsSelectable;
        if (editable) flags |= Qt::ItemIsEditable;
        item->setFlags(flags);

        if (!editable)
            item->setForeground(1, QBrush(QColor(150, 150, 150)));
    }

    paramTree_->blockSignals(false);
}

void MainWindow::onParamItemChanged(QTreeWidgetItem *item, int col) {
    if (col != 1 || !paramClient_ || currentParamNode_.isEmpty()) return;

    std::string name  = item->text(0).toStdString();
    QString     valStr = item->text(1);
    int         type  = item->data(0, Qt::UserRole).toInt();

    rclcpp::Parameter param;
    try {
        switch (static_cast<rclcpp::ParameterType>(type)) {
            case rclcpp::ParameterType::PARAMETER_BOOL:
                param = rclcpp::Parameter(name, valStr.toLower() == "true" || valStr == "1");
                break;
            case rclcpp::ParameterType::PARAMETER_INTEGER:
                param = rclcpp::Parameter(name, static_cast<int64_t>(valStr.toLongLong()));
                break;
            case rclcpp::ParameterType::PARAMETER_DOUBLE:
                param = rclcpp::Parameter(name, valStr.toDouble());
                break;
            case rclcpp::ParameterType::PARAMETER_STRING:
                param = rclcpp::Parameter(name, valStr.toStdString());
                break;
            default: return;
        }
    } catch (...) { return; }

    auto client = paramClient_;
    std::thread([client, param]() {
        auto f = client->set_parameters({param});
        f.wait_for(std::chrono::seconds(2));
    }).detach();
}
