#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>

#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"

using json = nlohmann::json;

namespace {

// Bir rengin HSV uzayindaki araligini tanimlar. Kirmizi gibi renkler
// HSV cemberinin 0 noktasini sardigi icin ikinci bir araliga da ihtiyac
// duyabilir (low2/high2); kullanilmiyorsa low2'nin H degeri -1 birakilir.
struct ColorRange {
  std::string name;
  cv::Scalar low1;
  cv::Scalar high1;
  cv::Scalar low2;
  cv::Scalar high2;
};

// Bu kadar kucuk bir alan, gorunutude "gurultu" (yanlis pozitif) sayilir.
// Arena'daki kutular/silindir kameraya yeterince yaklasinca bunu asar.
constexpr double kMinPixelArea = 150.0;

const std::vector<ColorRange> kColorRanges = {
    {"red",
     cv::Scalar(0, 110, 60), cv::Scalar(10, 255, 255),
     cv::Scalar(170, 110, 60), cv::Scalar(180, 255, 255)},
    {"green",
     cv::Scalar(40, 80, 60), cv::Scalar(85, 255, 255),
     cv::Scalar(-1, -1, -1), cv::Scalar(-1, -1, -1)},
    {"blue",
     cv::Scalar(95, 80, 60), cv::Scalar(130, 255, 255),
     cv::Scalar(-1, -1, -1), cv::Scalar(-1, -1, -1)},
};

}  // namespace

class ColorDetector : public rclcpp::Node {
public:
  ColorDetector() : Node("color_detector") {
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/camera", 10,
        [this](const sensor_msgs::msg::Image::SharedPtr msg) {
          this->image_callback(msg);
        });

    detection_pub_ = this->create_publisher<std_msgs::msg::String>(
        "/rover/vision/detections", 10);

    RCLCPP_INFO(this->get_logger(), "color_detector baslatildi. /camera dinleniyor...");
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr detection_pub_;

  // Verilen renk araligina uyan piksellerden en buyuk bitisik bolgeyi
  // (blob) bulur. Boyle bir bolge yoksa false doner.
  static bool find_largest_blob(
      const cv::Mat &hsv, const ColorRange &range,
      cv::Point2d &centroid_out, double &area_out) {
    cv::Mat mask;
    cv::inRange(hsv, range.low1, range.high1, mask);

    if (range.low2[0] >= 0.0) {
      cv::Mat mask2;
      cv::inRange(hsv, range.low2, range.high2, mask2);
      mask |= mask2;
    }

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    double best_area = 0.0;
    cv::Point2d best_centroid(0.0, 0.0);
    bool found = false;

    for (const auto &contour : contours) {
      const double area = cv::contourArea(contour);
      if (area < kMinPixelArea || area <= best_area) {
        continue;
      }
      const cv::Moments m = cv::moments(contour);
      if (m.m00 == 0.0) {
        continue;
      }
      best_area = area;
      best_centroid = cv::Point2d(m.m10 / m.m00, m.m01 / m.m00);
      found = true;
    }

    if (found) {
      centroid_out = best_centroid;
      area_out = best_area;
    }
    return found;
  }

  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception &e) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge donusum hatasi: %s", e.what());
      return;
    }

    cv::Mat hsv;
    cv::cvtColor(cv_ptr->image, hsv, cv::COLOR_BGR2HSV);

    json detections = json::array();

    for (const auto &range : kColorRanges) {
      cv::Point2d centroid;
      double area = 0.0;
      const bool visible = find_largest_blob(hsv, range, centroid, area);

      json entry;
      entry["color"] = range.name;
      entry["visible"] = visible;
      if (visible) {
        entry["cx"] = centroid.x;
        entry["cy"] = centroid.y;
        entry["area"] = area;
      }
      detections.push_back(entry);
    }

    json payload;
    payload["frame_width"] = cv_ptr->image.cols;
    payload["frame_height"] = cv_ptr->image.rows;
    payload["detections"] = detections;

    std_msgs::msg::String out_msg;
    out_msg.data = payload.dump();
    detection_pub_->publish(out_msg);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ColorDetector>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
