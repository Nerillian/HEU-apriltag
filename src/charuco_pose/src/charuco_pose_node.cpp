// ChArUco 板识别节点（第一步：只做标记检测与调试图发布）。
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
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cv_bridge/cv_bridge.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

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

    load_board(board_config);

    if (dump_every_n_ > 0) {
      std::filesystem::create_directories(dump_dir_);
      RCLCPP_INFO(
        get_logger(), "每 %d 帧保存一张调试图到 %s",
        dump_every_n_, dump_dir_.c_str());
    }

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/front/capture", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {on_image(msg);});
    debug_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/recognition/debug_image", rclcpp::SensorDataQoS());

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
    // CharucoBoard 内部会按 6x6 棋盘格 + 每格一个码 的规则生成 3D 角点和码的排布，
    // marker_ids 留空时使用 OpenCV 的默认连续 ID（0..17）。
    // OpenCV 4.5.4 的 charuco.hpp 只提供 (int, int, float, float, Ptr) 这个 5 参数重载，
    // 没有 (cv::Size, ...) 版本，所以前两个参数直接传方格数。
    board_ = cv::aruco::CharucoBoard::create(
      squares_x_, squares_y_,
      static_cast<float>(square_length_),
      static_cast<float>(marker_length_),
      dictionary_);
    detector_params_ = cv::aruco::DetectorParameters::create();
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

    const cv::Mat & image = cv_ptr->image;
    std::vector<std::vector<cv::Point2f>> marker_corners;
    std::vector<int> marker_ids;
    cv::aruco::detectMarkers(
      image, dictionary_, marker_corners, marker_ids, detector_params_);

    cv::Mat debug = image.clone();
    if (!marker_ids.empty()) {
      cv::aruco::drawDetectedMarkers(debug, marker_corners, marker_ids);
    }

    char text[64];
    std::snprintf(text, sizeof(text), "tags: %zu", marker_ids.size());
    cv::putText(
      debug, text, cv::Point(20, 50), cv::FONT_HERSHEY_SIMPLEX,
      1.2, cv::Scalar(0, 255, 255), 3, cv::LINE_AA);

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
  }

  std::string dictionary_name_;
  int squares_x_{6};
  int squares_y_{6};
  double square_length_{0.15};
  double marker_length_{0.12};
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::CharucoBoard> board_;
  cv::Ptr<cv::aruco::DetectorParameters> detector_params_;
  std::string dump_dir_{"/tmp/charuco_debug"};
  int dump_every_n_{0};
  std::size_t frame_count_{0};
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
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
