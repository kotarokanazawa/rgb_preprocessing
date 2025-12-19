#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <std_msgs/String.h>

#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>

#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>

#include <zbar.h>

class QrZbarNode
{
public:
  QrZbarNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
  : it_(nh)
  {
    pnh.param("draw", draw_, true);
    pnh.param("publish_annotated", publish_annotated_, true);

    sub_ = it_.subscribe(
  "image", 1, &QrZbarNode::cb, this,
  image_transport::TransportHints("raw", ros::TransportHints(), pnh)
);
    pub_annotated_ = it_.advertise("annotated", 1);
    pub_decoded_   = pnh.advertise<std_msgs::String>("decoded", 10);

    // ZBar 設定
    scanner_.set_config(zbar::ZBAR_NONE, zbar::ZBAR_CFG_ENABLE, 0);
    scanner_.set_config(zbar::ZBAR_QRCODE, zbar::ZBAR_CFG_ENABLE, 1);
  }

private:
  void cb(const sensor_msgs::ImageConstPtr& msg)
  {
    cv_bridge::CvImageConstPtr cv_ptr;
    try
    {
      // 2値化画像は MONO8 の想定（違う場合はここで合わせる）
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::MONO8);
    }
    catch (const cv_bridge::Exception& e)
    {
      ROS_WARN_STREAM_THROTTLE(1.0, "cv_bridge toCvShare(MONO8) failed: " << e.what());
      return;
    }

    const cv::Mat& mono = cv_ptr->image;
    if (mono.empty())
      return;

    // ZBar は 8bit 1ch を期待
    zbar::Image zimg(mono.cols, mono.rows, "Y800", mono.data, mono.cols * mono.rows);

    // スキャン
    int n = scanner_.scan(zimg);

    // 描画用（BGR）
    cv::Mat annotated;
    if (publish_annotated_)
      cv::cvtColor(mono, annotated, cv::COLOR_GRAY2BGR);

    std::string all_text;
    if (n > 0)
    {
      for (auto sym = zimg.symbol_begin(); sym != zimg.symbol_end(); ++sym)
      {
        const std::string data = sym->get_data();
        if (!all_text.empty()) all_text += "\n";
        all_text += data;

        if (publish_annotated_ && draw_)
        {
          // 四角形（QR の輪郭点）を取得して外接矩形を描く
          int min_x =  1e9, min_y =  1e9;
          int max_x = -1e9, max_y = -1e9;

          const int loc_size = sym->get_location_size();
          for (int i = 0; i < loc_size; ++i)
          {
            int x = sym->get_location_x(i);
            int y = sym->get_location_y(i);
            min_x = std::min(min_x, x);
            min_y = std::min(min_y, y);
            max_x = std::max(max_x, x);
            max_y = std::max(max_y, y);
          }

          min_x = std::max(0, min_x);
          min_y = std::max(0, min_y);
          max_x = std::min(annotated.cols - 1, max_x);
          max_y = std::min(annotated.rows - 1, max_y);

          cv::rectangle(annotated, cv::Point(min_x, min_y), cv::Point(max_x, max_y),
                        cv::Scalar(0, 255, 0), 2);

          // テキスト描画（矩形の左上付近）
          const int base_y = std::max(0, min_y - 6);
          cv::putText(annotated, data, cv::Point(min_x, base_y),
                      cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);
        }
      }
    }

    // 文字列 publish（検出なしなら空文字）
    {
      std_msgs::String out;
      out.data = all_text;
      pub_decoded_.publish(out);
    }

    // 画像 publish
    if (publish_annotated_)
    {
      cv_bridge::CvImage out_img;
      out_img.header = msg->header;
      out_img.encoding = sensor_msgs::image_encodings::BGR8;
      out_img.image = annotated;
      pub_annotated_.publish(out_img.toImageMsg());
    }

    // ZBar の Image はここで data を解放しない（mono.data を参照しているだけ）
    zimg.set_data(nullptr, 0);
  }

  image_transport::ImageTransport it_;
  image_transport::Subscriber sub_;
  image_transport::Publisher pub_annotated_;
  ros::Publisher pub_decoded_;

  zbar::ImageScanner scanner_;

  bool draw_{true};
  bool publish_annotated_{true};
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "qr_zbar_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  QrZbarNode node(nh, pnh);
  ros::spin();
  return 0;
}
