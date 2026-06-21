#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "cv_bridge/cv_bridge.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/int32.hpp" 
#include "sensor_msgs/msg/compressed_image.hpp" 

#include <opencv2/core.hpp>
#include "opencv2/opencv.hpp"
#include "opencv2/objdetect/objdetect.hpp"
#include "opencv2/highgui/highgui.hpp"
#include "opencv2/imgproc/imgproc.hpp"
#include "opencv2/highgui/highgui_c.h"
#include "opencv2/videoio/videoio_c.h"

using namespace std::chrono_literals;

#define COLOR_RED   1
#define COLOR_GREEN 2
#define COLOR_BLUE  3

const int CAMERA_WIDTH = 320;
const int CAMERA_HEIGHT = 240;
const int CAMERA_FPS = 30;

cv::Point ColorDetect(cv::Mat& frame, int colorCode) {
    cv::Mat frame_hsv;
    cv::Mat frame_gray;
    int sommeX = 0, sommeY = 0;
    int nbPixels = 0;
    cv::Point objectPos = cv::Point(-1, -1);

    cv::Scalar lowerb, upperb;

    switch(colorCode) {
        case COLOR_RED:
            lowerb = cv::Scalar(159, 135, 135);
            upperb = cv::Scalar(179, 255, 255);
            break;
        case COLOR_GREEN:
            lowerb = cv::Scalar(45, 150, 100);
            upperb = cv::Scalar(75, 255, 255);
            break;
        case COLOR_BLUE:
            lowerb = cv::Scalar(110, 150, 100);
            upperb = cv::Scalar(130, 255, 255);
            break;
        default:
            lowerb = cv::Scalar(110, 150, 100);
            upperb = cv::Scalar(130, 255, 255);
            break;
    }

    cv::cvtColor(frame, frame_hsv, cv::COLOR_BGR2HSV);
    frame_gray = cv::Mat(frame_hsv.rows, frame_hsv.cols, CV_8UC1);

    cv::inRange(frame_hsv, lowerb, upperb, frame_gray);

    for(int i = 0; i < frame_gray.rows; i++) {
        uchar* row_ptr = frame_gray.ptr<uchar>(i); 
        for(int j = 0; j < frame_gray.cols; j++) {
            if(row_ptr[j] == 255) { 
                sommeX += j;
                sommeY += i;
                nbPixels++;
            }
        }
    }

    if(nbPixels > 0) {
        objectPos = cv::Point(sommeX / nbPixels, sommeY / nbPixels);
    }

    if(objectPos.x != -1 && objectPos.y != -1) {
        cv::Scalar cor_circulo = (colorCode == COLOR_RED) ? cv::Scalar(0, 0, 255) :
                                 (colorCode == COLOR_GREEN) ? cv::Scalar(0, 255, 0) :
                                 cv::Scalar(255, 0, 0); 
        
        cv::ellipse(frame, objectPos, cv::Size(10, 10), 0, 0, 360, cor_circulo, 3);
    }

    return objectPos;
}

class CameraPublisher : public rclcpp::Node {
public:
  CameraPublisher() : Node("RPI_Node"), count_(0), cor_atual_(COLOR_BLUE) { 
    
    auto qos_profile = rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
    qos_profile.reliability(rclcpp::ReliabilityPolicy::BestEffort);
    qos_profile.durability(rclcpp::DurabilityPolicy::Volatile);
    qos_profile.history(rclcpp::HistoryPolicy::KeepLast);
    qos_profile.keep_last(1);
    
    publisher_src_frame = this->create_publisher<sensor_msgs::msg::CompressedImage>("image_topic/compressed", qos_profile);
    
    publisher_tracking_cmd_ = this->create_publisher<std_msgs::msg::String>("/pilot/tracking_cmd", 10);
    
    subscription_color_ = this->create_subscription<std_msgs::msg::Int32>(
        "/color_command", 10, 
        [this](const std_msgs::msg::Int32::SharedPtr msg) {
            this->cor_atual_ = msg->data;
            RCLCPP_INFO(this->get_logger(), "MUDANCA DE COR! Novo alvo: %d (1=Vm, 2=Vd, 3=Az)", this->cor_atual_);
        });

    capture.open(0);
    capture.set(cv::CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH);
    capture.set(cv::CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT);
    capture.set(cv::CAP_PROP_FPS, CAMERA_FPS);
    
    timer_ = this->create_wall_timer(33ms, std::bind(&CameraPublisher::timer_callback, this));
  }

private:
  void timer_callback() {
    cv::Mat frame;
    capture >> frame; 

    if (!frame.empty()) {
        
        cv::Point baricentro = ColorDetect(frame, cor_atual_);
        
        // --- LÓGICA DE CONTROLE DIFERENCIAL ---
        std_msgs::msg::String msg_cmd;

        int rpm_esq = 0;
        int rpm_dir = 0;
        
        if (baricentro.x != -1) { 

            int erro_x = baricentro.x - (CAMERA_WIDTH / 2); 
            float kp = 5; 
            int rpm_base = 1200; 

            int ajuste = erro_x * kp; 
            
            int rpm_esq = + ajuste;
            int rpm_dir = - ajuste; 

            // Formatando a string: "1500 1450"
            msg_cmd.data = std::to_string(rpm_esq) + " " + std::to_string(rpm_dir);
        } else {
            msg_cmd.data = "0 0";
        }
        
        publisher_tracking_cmd_->publish(msg_cmd);
        // ------------------------------------------------

        std::vector<uchar> buffer;
        std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, 70}; 
        cv::imencode(".jpg", frame, buffer, params);

        auto msg = sensor_msgs::msg::CompressedImage();
        msg.header.stamp = this->get_clock()->now();
        msg.header.frame_id = "camera";
        msg.format = "jpeg";
        msg.data = buffer;

        publisher_src_frame->publish(msg);
    }
  }

  int cor_atual_; 
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr publisher_src_frame;
  
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_tracking_cmd_;
  
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscription_color_; 
  cv::VideoCapture capture;
  size_t count_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraPublisher>());
  rclcpp::shutdown();
  return 0;
}