#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <std_msgs/String.h>

#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>

#include <opencv2/imgproc.hpp>

#include <apriltag/apriltag.h>
#include <apriltag/tagStandard41h12.h>

class AprilTagNode
{
public:
  AprilTagNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
  : it_(nh)
  {
    pnh.param("publish_annotated", publish_annotated_, true);
    pnh.param("draw", draw_, true);

    sub_ = it_.subscribe("image", 1, &AprilTagNode::cb, this);
    pub_annotated_ = it_.advertise("annotated", 1);
    pub_text_ = pnh.advertise<std_msgs::String>("detections_text", 10);

    // AprilTag detector
    tf_ = tagStandard41h12_create();
    td_ = apriltag_detector_create();
    apriltag_detector_add_family(td_, tf_);

    td_->quad_decimate = 1.0;
    td_->quad_sigma    = 0.0;
    td_->nthreads      = 2;
    td_->debug         = 0;
    td_->refine_edges  = 1;
  }

  ~AprilTagNode()
  {
    apriltag_detector_destroy(td_);
    tagStandard41h12_destroy(tf_);
  }

private:
  void cb(const sensor_msgs::ImageConstPtr& msg)
  {
    cv_bridge::CvImageConstPtr cv_ptr;
    try
    {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::MONO8);
    }
    catch (const cv_bridge::Exception& e)
    {
      ROS_WARN_STREAM_THROTTLE(1.0, "cv_bridge error: " << e.what());
      return;
    }

    const cv::Mat& mono = cv_ptr->image;
    if (mono.empty()) return;

    image_u8_t img = {
      .width  = mono.cols,
      .height = mono.rows,
      .stride = mono.cols,
      .buf    = mono.data
    };

    zarray_t* detections = apriltag_detector_detect(td_, &img);

    cv::Mat annotated;
    if (publish_annotated_)
      cv::cvtColor(mono, annotated, cv::COLOR_GRAY2BGR);

    std::string text;

    for (int i = 0; i < zarray_size(detections); i++)
    {
      apriltag_detection_t* det;
      zarray_get(detections, i, &det);

      if (!text.empty()) text += "\n";
      text += "id=" + std::to_string(det->id);

      if (publish_annotated_ && draw_)
      {
        // 4隅
        cv::Point p0(det->p[0][0], det->p[0][1]);
        cv::Point p1(det->p[1][0], det->p[1][1]);
        cv::Point p2(det->p[2][0], det->p[2][1]);
        cv::Point p3(det->p[3][0], det->p[3][1]);

        cv::line(annotated, p0, p1, {0,255,0}, 2);
        cv::line(annotated, p1, p2, {0,255,0}, 2);
        cv::line(annotated, p2, p3, {0,255,0}, 2);
        cv::line(annotated, p3, p0, {0,255,0}, 2);

        cv::putText(annotated,
                    "id:" + std::to_string(det->id),
                    p0,
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.6,
                    {0,255,0},
                    2);
      }
    }

    apriltag_detections_destroy(detections);

    // 文字列 publish
    std_msgs::String out;
    out.data = text;
    pub_text_.publish(out);

    // 画像 publish
    if (publish_annotated_)
    {
      cv_bridge::CvImage out_img;
      out_img.header = msg->header;
      out_img.encoding = sensor_msgs::image_encodings::BGR8;
      out_img.image = annotated;
      pub_annotated_.publish(out_img.toImageMsg());
    }
  }

  image_transport::ImageTransport it_;
  image_transport::Subscriber sub_;
  image_transport::Publisher pub_annotated_;
  ros::Publisher pub_text_;

  apriltag_detector_t* td_{nullptr};
  apriltag_family_t*   tf_{nullptr};

  bool publish_annotated_{true};
  bool draw_{true};
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "apriltag_detect_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  AprilTagNode node(nh, pnh);
  ros::spin();
  return 0;
}
