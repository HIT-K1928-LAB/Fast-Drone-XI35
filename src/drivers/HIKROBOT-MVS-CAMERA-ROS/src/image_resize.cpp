#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <string>

// 等比缩放节点：订阅相机图像，按比例或目标宽高等比缩放后重新发布
// 用法见 launch/image_resizer.launch
class ImageResizer
{
public:
  ImageResizer(ros::NodeHandle& nh, ros::NodeHandle& pnh)
    : it_(nh)
  {
    // ---------- 参数读取 ----------
    pnh.param("scale", scale_, 0.5);                 // 缩放系数：>1 放大，<1 缩小，=1 原尺寸
    pnh.param("target_width", target_width_, 0);     // 目标宽，0 表示用 scale
    pnh.param("target_height", target_height_, 0);   // 目标高，0 表示用 scale
    pnh.param("keep_aspect_ratio", keep_ar_, true);  // 目标宽高模式下是否保持比例
    pnh.param("interpolation", interp_name_, std::string("linear"));

    if (interp_name_ == "nearest") interp_ = cv::INTER_NEAREST;
    else if (interp_name_ == "area")   interp_ = cv::INTER_AREA;
    else if (interp_name_ == "cubic")   interp_ = cv::INTER_CUBIC;
    else                                interp_ = cv::INTER_LINEAR;

    std::string in_topic, out_topic;
    pnh.param("input",  in_topic,  std::string("/hikrobot_camera/rgb"));
    pnh.param("output", out_topic, std::string("/hikrobot_camera/rgb/resized"));

    sub_ = it_.subscribe(in_topic, 1, &ImageResizer::callback, this);
    pub_ = it_.advertise(out_topic, 1);

    ROS_INFO("image_resizer: input=%s output=%s scale=%.2f target=%dx%d keep_ar=%d",
             in_topic.c_str(), out_topic.c_str(), scale_,
             target_width_, target_height_, keep_ar_);
  }

  void callback(const sensor_msgs::ImageConstPtr& msg)
  {
    cv::Mat img;
    try
    {
      // 统一转成 bgr8，兼容灰度/彩色输入
      img = cv_bridge::toCvShare(msg, "bgr8")->image;
    }
    catch (const cv_bridge::Exception& e)
    {
      ROS_ERROR("cv_bridge exception: %s", e.what());
      return;
    }
    if (img.empty()) return;

    cv::Size new_size;

    if (target_width_ > 0 && target_height_ > 0)
    {
      // 目标宽高模式：把图塞进目标框内，保持宽高比
      int w = target_width_;
      int h = target_height_;
      if (keep_ar_)
      {
        const double ar = static_cast<double>(img.cols) / img.rows;
        if (static_cast<double>(w) / ar > h)
          w = cvRound(h * ar);
        else
          h = cvRound(w / ar);
      }
      new_size = cv::Size(w, h);
    }
    else
    {
      // 比例模式：宽高同乘 scale，天然保持比例
      new_size = cv::Size(cvRound(img.cols * scale_),
                           cvRound(img.rows * scale_));
    }

    if (new_size.width <= 0 || new_size.height <= 0)
    {
      ROS_WARN_THROTTLE(1.0, "invalid output size %dx%d", new_size.width, new_size.height);
      return;
    }

    cv::Mat out;
    cv::resize(img, out, new_size, 0.0, 0.0, interp_);

    sensor_msgs::ImagePtr out_msg =
      cv_bridge::CvImage(msg->header, "bgr8", out).toImageMsg();
    pub_.publish(out_msg);
  }

private:
  image_transport::ImageTransport it_;
  image_transport::Subscriber sub_;
  image_transport::Publisher  pub_;

  double scale_ = 0.5;
  int    target_width_  = 0;
  int    target_height_ = 0;
  bool   keep_ar_ = true;
  int    interp_ = cv::INTER_LINEAR;
  std::string interp_name_ = "linear";
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "image_resizer");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  ImageResizer node(nh, pnh);
  ros::spin();
  return 0;
}
