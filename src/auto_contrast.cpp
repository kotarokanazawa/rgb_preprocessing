#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>

#include <opencv2/imgproc.hpp>
#include <opencv2/core.hpp>

class ImageFilterNode
{
public:
  ImageFilterNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
  : it_(nh)
  {
    pnh.param("debug", debug_, false);
    pnh.param("block_size", block_size_, 215);
    pnh.param("C", C_, 1.0);
    pnh.param("clahe_clip_limit", clahe_clip_limit_, 0.5);
    pnh.param("dilate_ksize", dilate_ksize_, 1);

    // block_size は奇数にしておく（adaptiveThresholdの要件）
    if (block_size_ < 3) block_size_ = 3;
    if (block_size_ % 2 == 0) block_size_ += 1;

    // dilate kernel サイズも奇数推奨
    if (dilate_ksize_ < 1) dilate_ksize_ = 1;
    if (dilate_ksize_ % 2 == 0) dilate_ksize_ += 1;

    sub_ = it_.subscribe("input", 1, &ImageFilterNode::cb, this,
                         image_transport::TransportHints("raw", ros::TransportHints(), pnh));

    pub_binary_ = it_.advertise("auto_contrast/binary", 1);

    if (debug_)
    {
      pub_grey_            = it_.advertise("debug/grey", 1);
      pub_equalized_       = it_.advertise("debug/equalized", 1);
      pub_binary_pre_      = it_.advertise("debug/binary_pre_dilate", 1);
      pub_binary_final_    = it_.advertise("debug/binary_final", 1);
    }
  }

private:
  void cb(const sensor_msgs::ImageConstPtr& msg)
  {
    cv_bridge::CvImageConstPtr cv_ptr;
    try
    {
      // 入力を RGB8 として扱う（入力がBGR8ならここをBGR8にする）
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::RGB8);
    }
    catch (const cv_bridge::Exception& e)
    {
      ROS_WARN_STREAM_THROTTLE(1.0, "cv_bridge toCvShare failed: " << e.what());
      return;
    }

    // 1) グレースケール化
    cv::Mat grey;
    {
      // cv_bridge経由の変換を避けたい場合は cv::cvtColor でも良い
      cv_bridge::CvImagePtr grey_ptr;
      try
      {
        grey_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO8);
      }
      catch (const cv_bridge::Exception& e)
      {
        ROS_WARN_STREAM_THROTTLE(1.0, "toCvCopy(MONO8) failed: " << e.what());
        return;
      }
      grey = grey_ptr->image;
      if (debug_) publishDebug(msg->header, "debug/grey", grey, pub_grey_);
    }

    // 2) CLAHE
    cv::Mat equalized;
    {
      cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE();
      clahe->setClipLimit(clahe_clip_limit_);
      clahe->apply(grey, equalized);
      if (debug_) publishDebug(msg->header, "debug/equalized", equalized, pub_equalized_);
    }

    // 3) 適応的閾値
    cv::Mat binary_pre;
    {
      binary_pre = cv::Mat(equalized.size(), CV_8UC1);
      cv::adaptiveThreshold(equalized, binary_pre,
                            255,
                            cv::ADAPTIVE_THRESH_GAUSSIAN_C,
                            cv::THRESH_BINARY,
                            block_size_,
                            C_);
      if (debug_) publishDebug(msg->header, "debug/binary_pre_dilate", binary_pre, pub_binary_pre_);
    }



    // 4) 膨張（黒画素を膨張させる）
    cv::Mat binary = binary_pre.clone();


    // publish（本命）
    cv_bridge::CvImage out;
    out.header = msg->header;
    out.encoding = sensor_msgs::image_encodings::MONO8;
    out.image = binary;
    pub_binary_.publish(out.toImageMsg());
  }

  void publishDebug(const std_msgs::Header& header,
                    const std::string& /*topic_name*/,
                    const cv::Mat& mat,
                    image_transport::Publisher& pub)
  {
    if (!pub) return;
    cv_bridge::CvImage dbg;
    dbg.header = header;
    dbg.encoding = sensor_msgs::image_encodings::MONO8;
    dbg.image = mat;
    pub.publish(dbg.toImageMsg());
  }

  image_transport::ImageTransport it_;
  image_transport::Subscriber sub_;

  image_transport::Publisher pub_binary_;

  bool debug_{false};
  int block_size_{215};
  double C_{1.0};
  double clahe_clip_limit_{0.5};
  int dilate_ksize_{1};

  // debug publishers
  image_transport::Publisher pub_grey_;
  image_transport::Publisher pub_equalized_;
  image_transport::Publisher pub_binary_pre_;
  image_transport::Publisher pub_binary_final_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "image_filter_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  ImageFilterNode node(nh, pnh);
  ros::spin();
  return 0;
}
