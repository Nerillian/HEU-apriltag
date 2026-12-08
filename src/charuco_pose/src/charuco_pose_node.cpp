// ChArUco 板识别与位姿解算节点。
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <builtin_interfaces/msg/time.hpp>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <interfaces/msg/board_observation.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

namespace charuco_pose
{
namespace
{

// 把 board.yaml 里的字典名字转成 OpenCV 的预定义字典枚举。
int dictionary_from_name(const std::string & name)
{
  static const std::map<std::string, int> table{
    {"DICT_4X4_50", cv::aruco::DICT_4X4_50},
    {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
    {"DICT_4X4_250", cv::aruco::DICT_4X4_250},
    {"DICT_5X5_50", cv::aruco::DICT_5X5_50},
    {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
    {"DICT_6X6_50", cv::aruco::DICT_6X6_50},
    {"DICT_6X6_100", cv::aruco::DICT_6X6_100},
    {"DICT_7X7_50", cv::aruco::DICT_7X7_50},
    {"DICT_7X7_100", cv::aruco::DICT_7X7_100},
  };
  const auto it = table.find(name);
  if (it == table.end()) {
    throw std::runtime_error("unsupported aruco dictionary: " + name);
  }
  return it->second;
}

// 旋转向量 -> 四元数（不引入 tf2，避免多一个依赖）。
geometry_msgs::msg::Quaternion quaternion_from_rvec(const cv::Mat & rvec)
{
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  const double m00 = R.at<double>(0, 0), m01 = R.at<double>(0, 1), m02 = R.at<double>(0, 2);
  const double m10 = R.at<double>(1, 0), m11 = R.at<double>(1, 1), m12 = R.at<double>(1, 2);
  const double m20 = R.at<double>(2, 0), m21 = R.at<double>(2, 1), m22 = R.at<double>(2, 2);

  double w = 0.0, x = 0.0, y = 0.0, z = 0.0;
  const double trace = m00 + m11 + m22;
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    w = 0.25 * s;
    x = (m21 - m12) / s;
    y = (m02 - m20) / s;
    z = (m10 - m01) / s;
  } else if (m00 > m11 && m00 > m22) {
    const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
    w = (m21 - m12) / s;
    x = 0.25 * s;
    y = (m01 + m10) / s;
    z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
    w = (m02 - m20) / s;
    x = (m01 + m10) / s;
    y = 0.25 * s;
    z = (m12 + m21) / s;
  } else {
    const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
    w = (m10 - m01) / s;
    x = (m02 + m20) / s;
    y = (m12 + m21) / s;
    z = 0.25 * s;
  }

  const double norm = std::sqrt(w * w + x * x + y * y + z * z);
  geometry_msgs::msg::Quaternion q;
  q.w = w / norm;
  q.x = x / norm;
  q.y = y / norm;
  q.z = z / norm;
  return q;
}

}  // namespace

class CharucoPoseNode : public rclcpp::Node
{
public:
  CharucoPoseNode()
  : Node("charuco_pose")
  {
    const auto board_config = declare_parameter<std::string>("board_config", std::string());
    dump_every_n_ = declare_parameter<int>("dump_every_n", 0);
    dump_dir_ = declare_parameter<std::string>("dump_dir", "/tmp/charuco_debug");
    input_timeout_sec_ = declare_parameter<double>("input_timeout", 1.0);

    load_board(board_config);

    if (dump_every_n_ > 0) {
      std::filesystem::create_directories(dump_dir_);
      RCLCPP_INFO(
        get_logger(), "每 %d 帧保存一张调试图到 %s",
        dump_every_n_, dump_dir_.c_str());
    }

    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/front/camera_info", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {on_info(msg);});
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/front/capture", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {on_image(msg);});

    debug_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/recognition/debug_image", rclcpp::SensorDataQoS());
    // 位姿是低频状态量，用默认的 reliable QoS：
    // best_effort 的发布端和默认(reliable)的订阅端不兼容，ros2 topic echo 会一条都收不到。
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/recognition/board_pose", rclcpp::QoS(10));
    obs_pub_ = create_publisher<interfaces::msg::BoardObservation>(
      "/recognition/board_observation", rclcpp::QoS(10));

    // 输入超时监视：图像流断掉时也要持续发状态，否则下游只能看到"位姿停了"。
    start_time_ = this->now();
    stale_timer_ = create_wall_timer(
      std::chrono::milliseconds(200), [this]() {on_stale_timer();});

    RCLCPP_INFO(
      get_logger(), "板子: %s, %d x %d 方格, 格长 %.3f m, 码长 %.3f m",
      dictionary_name_.c_str(), squares_x_, squares_y_, square_length_, marker_length_);
  }

private:
  // 用 OpenCV FileStorage 直接读仓库里的 config/board.yaml（它本身就是 OpenCV YAML）。
  void load_board(const std::string & path)
  {
    if (path.empty()) {
      throw std::runtime_error("parameter board_config is empty, point it to config/board.yaml");
    }
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
      throw std::runtime_error("cannot open board config: " + path);
    }

    fs["dictionary"] >> dictionary_name_;
    fs["squares_x"] >> squares_x_;
    fs["squares_y"] >> squares_y_;
    fs["square_length_m"] >> square_length_;
    fs["marker_length_m"] >> marker_length_;

    if (dictionary_name_.empty() || squares_x_ <= 0 || squares_y_ <= 0 ||
      square_length_ <= 0.0 || marker_length_ <= 0.0)
    {
      throw std::runtime_error("board config is incomplete: " + path);
    }

    dictionary_ = cv::aruco::getPredefinedDictionary(dictionary_from_name(dictionary_name_));
    // OpenCV 4.5.4 的 charuco.hpp 只提供 (int, int, float, float, Ptr) 这个 5 参数重载，
    // 没有 (cv::Size, ...) 版本，所以前两个参数直接传方格数。
    board_ = cv::aruco::CharucoBoard::create(
      squares_x_, squares_y_,
      static_cast<float>(square_length_),
      static_cast<float>(marker_length_),
      dictionary_);
    detector_params_ = cv::aruco::DetectorParameters::create();

    // chessboardCorners 的原点在左上角第一个内角点，而作业要求位姿以板中心为原点。
    // 内角点网格在板内对称内缩，所以它的几何中心就是板中心。
    const auto & corners = board_->chessboardCorners;
    board_center_ = cv::Point3f(
      (corners.front().x + corners.back().x) * 0.5f,
      (corners.front().y + corners.back().y) * 0.5f, 0.0f);
  }

  void on_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg)
  {
    if (msg->k[0] <= 0.0 || msg->k[4] <= 0.0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "camera_info 里的 K 无效, 忽略");
      return;
    }
    camera_matrix_ = (cv::Mat_<double>(3, 3) <<
      msg->k[0], msg->k[1], msg->k[2],
      msg->k[3], msg->k[4], msg->k[5],
      msg->k[6], msg->k[7], msg->k[8]);
    dist_coeffs_ = cv::Mat(1, static_cast<int>(msg->d.size()), CV_64F);
    for (size_t i = 0; i < msg->d.size(); ++i) {
      dist_coeffs_.at<double>(0, static_cast<int>(i)) = msg->d[i];
    }
    if (!has_camera_info_) {
      has_camera_info_ = true;
      RCLCPP_INFO(
        get_logger(), "收到相机内参: fx=%.2f fy=%.2f cx=%.2f cy=%.2f",
        msg->k[0], msg->k[4], msg->k[2], msg->k[5]);
    }
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception & error) {
      RCLCPP_ERROR(get_logger(), "图像无法转换成 bgr8: %s", error.what());
      return;
    }

    last_image_time_ = this->now();
    seen_image_ = true;

    const cv::Mat & image = cv_ptr->image;
    std::vector<std::vector<cv::Point2f>> marker_corners;
    std::vector<int> marker_ids;
    cv::aruco::detectMarkers(
      image, dictionary_, marker_corners, marker_ids, detector_params_);

    cv::Mat debug = image.clone();
    if (!marker_ids.empty()) {
      cv::aruco::drawDetectedMarkers(debug, marker_corners, marker_ids);
    }

    const bool pose_ok = estimate_pose(msg, image, marker_corners, marker_ids, debug);

    char text[128];
    std::snprintf(text, sizeof(text), "tags: %zu", marker_ids.size());
    cv::putText(
      debug, text, cv::Point(20, 50), cv::FONT_HERSHEY_SIMPLEX,
      1.2, cv::Scalar(0, 255, 255), 3, cv::LINE_AA);

    if (pose_ok) {
      std::snprintf(
        text, sizeof(text), "X=%.3f Y=%.3f Z=%.3f m",
        last_tvec_.at<double>(0), last_tvec_.at<double>(1), last_tvec_.at<double>(2));
      cv::putText(
        debug, text, cv::Point(20, 100), cv::FONT_HERSHEY_SIMPLEX,
        1.0, cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
    } else if (has_last_pose_) {
      // 用上一次成功的位姿，把板子的四条边投影出来，标出"最后看到它的位置"
      const float half = static_cast<float>(squares_x_ * square_length_ * 0.5);
      const std::vector<cv::Point3f> corners{
        {-half, -half, 0.0f}, {half, -half, 0.0f},
        {half, half, 0.0f}, {-half, half, 0.0f}};
      std::vector<cv::Point2f> projected;
      cv::projectPoints(
        corners, last_rvec_, last_tvec_, camera_matrix_, dist_coeffs_, projected);
      std::vector<cv::Point> polygon;
      polygon.reserve(projected.size());
      for (const auto & p : projected) {
        polygon.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
      }
      cv::polylines(debug, polygon, true, cv::Scalar(0, 165, 255), 3, cv::LINE_AA);
      
      std::snprintf(
        text, sizeof(text), "STALE %.1f s", (this->now() - last_pose_time_).seconds());
      cv::putText(
        debug, text, cv::Point(20, 100), cv::FONT_HERSHEY_SIMPLEX,
        1.0, cv::Scalar(0, 165, 255), 2, cv::LINE_AA);
    }

    if (dump_every_n_ > 0 &&
      (++frame_count_ % static_cast<std::size_t>(dump_every_n_)) == 0)
    {
      char path[512];
      std::snprintf(
        path, sizeof(path), "%s/frame_%06zu.png", dump_dir_.c_str(), frame_count_);
      cv::imwrite(path, debug);
    }

    auto out = cv_bridge::CvImage(msg->header, "bgr8", debug).toImageMsg();
    debug_pub_->publish(*out);

    publish_observation(msg->header, marker_ids, pose_ok, false);
  }

  // 插值棋盘角点 -> solvePnP -> 发布位姿；返回本帧是否解算成功。
  bool estimate_pose(
    const sensor_msgs::msg::Image::ConstSharedPtr & msg,
    const cv::Mat & image,
    const std::vector<std::vector<cv::Point2f>> & marker_corners,
    const std::vector<int> & marker_ids,
    cv::Mat & debug)
  {
    if (!has_camera_info_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "还没收到 camera_info, 跳过位姿解算");
      return false;
    }
    if (marker_ids.size() < 4) {
      return false;
    }

    cv::Mat charuco_corners;
    cv::Mat charuco_ids;
    const int corner_count = cv::aruco::interpolateCornersCharuco(
      marker_corners, marker_ids, image, board_, charuco_corners, charuco_ids,
      camera_matrix_, dist_coeffs_);

    if (corner_count < 6) {
      return false;
    }

    // 用检测到的角点 id 取出对应的 3D 点，并平移到板中心坐标系。
    std::vector<cv::Point3f> object_points;
    object_points.reserve(static_cast<size_t>(corner_count));
    for (int i = 0; i < corner_count; ++i) {
      const int id = charuco_ids.at<int>(i);
      object_points.push_back(board_->chessboardCorners[id] - board_center_);
    }

    cv::Mat rvec;
    cv::Mat tvec;
    if (!cv::solvePnP(
        object_points, charuco_corners, camera_matrix_, dist_coeffs_, rvec, tvec, false,
        cv::SOLVEPNP_ITERATIVE))
    {
      return false;
    }

    geometry_msgs::msg::PoseStamped pose;
    pose.header = msg->header;
    pose.pose.position.x = tvec.at<double>(0);
    pose.pose.position.y = tvec.at<double>(1);
    pose.pose.position.z = tvec.at<double>(2);
    pose.pose.orientation = quaternion_from_rvec(rvec);
    pose_pub_->publish(pose);

    // 记下这一次成功的结果，解算失败时用来兜底（时间戳保持原始图像时间，不刷新）。
    has_last_pose_ = true;
    last_pose_ = pose.pose;
    last_pose_stamp_ = msg->header.stamp;
    last_pose_time_ = rclcpp::Time(msg->header.stamp);
    last_tvec_ = tvec.clone();
    last_rvec_ = rvec.clone();

    cv::aruco::drawDetectedCornersCharuco(
      debug, charuco_corners, charuco_ids, cv::Scalar(255, 0, 0));
    cv::aruco::drawAxis(debug, camera_matrix_, dist_coeffs_, rvec, tvec, 0.2f);
    return true;
  }

  // 每帧（以及输入超时时）发布一次识别状态。
  void publish_observation(
    const std_msgs::msg::Header & header,
    const std::vector<int> & tag_ids,
    bool pose_valid,
    bool input_stale)
  {
    interfaces::msg::BoardObservation obs;
    obs.header = header;
    obs.tag_ids.assign(tag_ids.begin(), tag_ids.end());
    obs.pose_valid = pose_valid;
    obs.has_last_pose = has_last_pose_;
    obs.input_stale = input_stale;
    if (has_last_pose_) {
      obs.last_pose = last_pose_;
      obs.last_pose_stamp = last_pose_stamp_;
      obs.pose_age_sec = (this->now() - last_pose_time_).seconds();
    } else {
      obs.pose_age_sec = -1.0;
    }
    obs_pub_->publish(obs);
  }

  // 图像流断了也要持续报告状态，否则下游只能看到位姿"停住不动"。
  void on_stale_timer()
  {
    const auto now_t = this->now();
    const auto reference = seen_image_ ? last_image_time_ : start_time_;
    if ((now_t - reference).seconds() < input_timeout_sec_) {
      return;
    }
    std_msgs::msg::Header header;
    header.stamp = now_t;
    header.frame_id = "camera_frame";
    publish_observation(header, {}, false, true);
  }

  std::string dictionary_name_;
  int squares_x_{6};
  int squares_y_{6};
  double square_length_{0.15};
  double marker_length_{0.12};
  double input_timeout_sec_{1.0};
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::CharucoBoard> board_;
  cv::Ptr<cv::aruco::DetectorParameters> detector_params_;
  cv::Point3f board_center_{0.0f, 0.0f, 0.0f};
  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;
  bool has_camera_info_{false};

  bool has_last_pose_{false};
  geometry_msgs::msg::Pose last_pose_;
  builtin_interfaces::msg::Time last_pose_stamp_;
  rclcpp::Time last_pose_time_{0, 0, RCL_ROS_TIME};
  cv::Mat last_rvec_;
  cv::Mat last_tvec_;

  bool seen_image_{false};
  rclcpp::Time last_image_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time start_time_{0, 0, RCL_ROS_TIME};

  std::string dump_dir_{"/tmp/charuco_debug"};
  int dump_every_n_{0};
  std::size_t frame_count_{0};
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<interfaces::msg::BoardObservation>::SharedPtr obs_pub_;
  rclcpp::TimerBase::SharedPtr stale_timer_;
};

}  // namespace charuco_pose

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<charuco_pose::CharucoPoseNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("charuco_pose"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
