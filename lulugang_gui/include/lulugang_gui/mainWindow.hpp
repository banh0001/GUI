#ifndef MAINWINDOW_HPP
#define MAINWINDOW_HPP

#include <QMainWindow>
#include <QVBoxLayout>
#include <QApplication>
#include <QWidget>
#include <QPushButton>
#include <QTimer>
#include <QLineEdit>
#include <QLabel>
#include <QCloseEvent>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QKeyEvent>
#include <QDockWidget>
#include <QComboBox>
#include <QTreeWidget>
#include <QHeaderView>
#include <QMenuBar>

#include <atomic>
#include <thread>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <rviz_common/window_manager_interface.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/display_group.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>

namespace rviz_common { class Display; }

class MainWindow : public QMainWindow, public rviz_common::WindowManagerInterface {
    Q_OBJECT

public:
    MainWindow(QApplication *app,
               rviz_common::ros_integration::RosNodeAbstractionIface::WeakPtr rviz_ros_node,
               QWidget *parent = nullptr);
    ~MainWindow();

    QWidget *getParentWindow() override;
    rviz_common::PanelDockWidget *addPane(const QString &name, QWidget *pane,
                                          Qt::DockWidgetArea area, bool floating) override;
    void setStatus(const QString &message) override;
    bool eventFilter(QObject *obj, QEvent *event) override;

protected:
    void closeEvent(QCloseEvent *event) override;

private slots:
    void sendJoystickCommand();
    void updateFrame();
    void updateMapReceivedIndicator(bool received);
    void sendNavGoal();
    void cancelNavGoal();
    void switchToNavGoalTool();
    void switchToInteractTool();
    void switchToInitialPoseTool();
    void sendInitialPose();
    void toggleDisplay(rviz_common::Display *display, bool visible);
    void onKeyTimerTimeout();

private:
    // ── Setup functions ──
    void initializeRViz();
    void setupJoystickControls();
    void setupNavControls();
    void setupInitPoseControls();
    void setupLayerToggles();
    void setupReconfigurePanel();

    // ── RViz displays ──
    void setupGridDisplay();
    void setupTFDisplay();
    void setupMapDisplay();
    void setupRobotModelDisplay();
    void setupLaserScanDisplay();
    void setupGlobalCostmapDisplay();
    void setupLocalCostmapDisplay();
    void setupPathDisplay();
    void setupParticleCloudDisplay();
    void setupPoseDisplay();
    void setupFootprintDisplay();

    // ── ROS helpers ──
    void setupMapSubscriber();
    void setupNavClient();
    void updateNavStatus(const QString &text, const QString &color);

    // ── Qt core ──
    QApplication *app_;
    QWidget      *centralWidget_;
    QVBoxLayout  *mainLayout_;
    QLineEdit    *frameLineEdit_;
    QLabel       *mapReceivedIndicator_;

    // ── RViz core ──
    rviz_common::RenderPanel          *renderPanel_;
    rviz_common::VisualizationManager *manager_;

    // ── RViz displays ──
    rviz_common::Display *grid_;
    rviz_common::Display *tf_display_;
    rviz_common::Display *map_display_;
    rviz_common::Display *robot_model_display_;
    rviz_common::Display *laser_scan_display_;
    rviz_common::Display *global_costmap_display_;
    rviz_common::Display *local_costmap_display_;
    rviz_common::Display *global_path_display_;
    rviz_common::Display *local_path_display_;
    rviz_common::Display *particle_cloud_display_;
    rviz_common::Display *pose_display_;
    rviz_common::Display *footprint_display_;

    // ── ROS ──
    rviz_common::ros_integration::RosNodeAbstractionIface::WeakPtr rviz_ros_node_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr                     cmdVelPublisher_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initPosePublisher_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr               mapSubscriber_;
    geometry_msgs::msg::Twist currentTwist_;
    bool mapReceived_ = false;

    // ── Manual control ──
    QPushButton    *forwardButton_, *backwardButton_;
    QPushButton    *strafeLeftButton_, *strafeRightButton_;
    QPushButton    *rotateLeftButton_, *rotateRightButton_;
    QPushButton    *fwdLeftButton_,  *fwdRightButton_;
    QPushButton    *bwdLeftButton_,  *bwdRightButton_;
    QPushButton    *stopButton_;
    QDoubleSpinBox *linearSpeedSpin_;
    QDoubleSpinBox *angularSpeedSpin_;
    QTimer         *keyTimer_;

    // ── Nav2 action ──
    using NavToPose     = nav2_msgs::action::NavigateToPose;
    using NavGoalHandle = rclcpp_action::ClientGoalHandle<NavToPose>;
    rclcpp_action::Client<NavToPose>::SharedPtr navClient_;
    NavGoalHandle::SharedPtr                    navGoalHandle_;

    // ── Nav2 UI ──
    QLineEdit   *goalXInput_, *goalYInput_, *goalYawInput_;
    QPushButton *goButton_, *cancelNavButton_;
    QPushButton *navGoalToolButton_, *interactToolButton_;
    QLabel      *navStatusLabel_;

    // ── Initial Pose UI ──
    QLineEdit   *initPoseXInput_, *initPoseYInput_, *initPoseYawInput_;
    QPushButton *setInitPoseButton_, *initPoseToolButton_;

    // ── Dynamic Reconfigure panel ──
    QDockWidget   *reconfigDock_;
    QComboBox     *nodeSelector_;
    QTreeWidget   *paramTree_;
    rclcpp::Node::SharedPtr                              paramNode_;
    rclcpp::executors::SingleThreadedExecutor::SharedPtr paramExecutor_;
    std::shared_ptr<rclcpp::AsyncParametersClient>       paramClient_;
    std::thread    paramExecThread_;
    std::atomic<uint64_t> paramLoadGen_{0};
    QString        currentParamNode_;

    void onRefreshNodes();
    void onNodeChanged(int index);
    void loadNodeParams(const QString &nodeName);
    void populateParamTree(const std::vector<std::string> &names,
                           const std::vector<rclcpp::Parameter> &params,
                           const QString &nodeName);

private slots:
    void onParamItemChanged(QTreeWidgetItem *item, int col);
};

#endif // MAINWINDOW_HPP
