#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <deque>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <thread>
#include <string>
#include <cstdio>
#include <cstdlib>
#include <termios.h>
#include <unistd.h>
#include <cuda_runtime_api.h>
#include "rclcpp/rclcpp.hpp"
#include <opencv4/opencv2/opencv.hpp>
#include "yolov8.hpp"
#include "actCamera.hpp"
#include "depth_calculating.hpp"
#include "igevpp_engine.hpp"
#include "keyboard.hpp"
#include "node.hpp"
#include "frecord.hpp"
#include "autoThread.hpp"
#include "speed_calculating.hpp"
#include "coordinate_transformation.hpp"

#define GET_TIME

using namespace std;
        
atomic<bool> should_exit(false);
// int fps_get=0;
// std::mutex fpsmtx;

MindVision mvcamera;
// ActL515 l515_camera;
DepthCal depth_cal;
YOLOv8 *yolov8_left;
YOLOv8 *yolov8_right;
// YOLOv8 *yolov8_l515;
// IGEV *igevpp;
KeyboardHandler keyboard;
cv::TickMeter tk;
RateCalculator calculator;
TransformationCalculator transformation;

ThreadChannel<DataInThreads> update_preprocess;
ThreadChannel<DataInThreads> preprocess_recognize;
ThreadChannel<DataInThreads> recognize_depth;
ThreadChannel<DataInThreads> publishwithROS;
std::shared_ptr<BinocularCameraNode> node_publisher;
std::shared_ptr<BINO_Subscriber> node_subscriber;


void sigint_handler(int signum)
{
    std::cout << "Received SIGINT signal (" << signum << ")" << std::endl;
    should_exit = true;

    update_preprocess.cond.notify_all();
    preprocess_recognize.cond.notify_all();
    recognize_depth.cond.notify_all();
    publishwithROS.cond.notify_all();
    // mvcamera.disableCapture();
}

void bi_update(DataInThreads& data)
{
    // std::call_once(MindVision::captureStartFlag, [](){ mvcamera.startSoftTrigger(); });
    // transformation.getCoordinateData(data);
    mvcamera.frame_update();
    data.left_src = mvcamera.get_frame_l();
    data.right_src = mvcamera.get_frame_r();
    cv::rotate(data.left_src, data.left_src, ROTATE_90_CLOCKWISE);
    cv::rotate(data.right_src, data.right_src, ROTATE_90_CLOCKWISE);
    data.left_timestamp = mvcamera.frameTimestamps[0] + mvcamera.timestampTrans[0] - 45;
    data.right_timestamp = mvcamera.frameTimestamps[1] + mvcamera.timestampTrans[1] - 45;
    // std::cout << "时间戳差值：" << data.left_timestamp - data.coordinate_t << std::endl;
    // std::cout << "Update:" << "(" << data.left_timestamp << "," << data.right_timestamp << ")" << std::endl;
    // get_time(data);

    if (data.left_src.empty() || data.right_src.empty()) {
        std::cout << "[Warning] 2个摄像机未成功连接!!!" << std::endl;
        should_exit = true;
    }

    // auto now = std::chrono::high_resolution_clock::now();
    // auto duration = now.time_since_epoch();
    // auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
    // std::cout << "(" << data.left_timestamp << ", "  << data.right_timestamp << ", " << ms << ")" << std::endl;


    // if (!data.left_src.empty() && !data.right_src.empty()) {
    //     keyboard.add_image(data.left_src, "left_corr");
    //     keyboard.add_image(data.right_src, "right_corr");
    // }
    // if (!data.left_src.empty() && !data.right_src.empty()) {
    //     cv::namedWindow("left_src", cv::WINDOW_NORMAL);
    //     cv::namedWindow("right_src", cv::WINDOW_NORMAL);
    //     cv::imshow("right_src", data.right_src);
    //     cv::imshow("left_src", data.left_src);
    //     cv::waitKey(1);
    // }
}

void bi_preprocess(DataInThreads& data)
{
    depth_cal.stereo_correction(data.left_src,data.right_src);
    data.left_corr = depth_cal.get_rectifyImageL();
    data.right_corr = depth_cal.get_rectifyImageR();

    // int fontFace = cv::FONT_HERSHEY_SIMPLEX; // 字体类型
    // double fontScale = 1.0;                  // 字体缩放比例
    // int thickness = 2;                       // 线条粗细
    // cv::Point textOrg(20, 50);               // 文字左下角的起始坐标 (x, y)
    // cv::Scalar color(0, 0, 255);
    // std::string timestampL = std::to_string(data.left_timestamp);
    // std::string timestampR = std::to_string(data.right_timestamp);

    // cv::putText(data.left_corr, timestampL, textOrg, fontFace, fontScale, color, thickness);
    // cv::putText(data.right_corr, timestampR, textOrg, fontFace, fontScale, color, thickness);

    // if (!data.left_corr.empty() && !data.right_corr.empty()) {
    //     cv::namedWindow("left_corr", cv::WINDOW_NORMAL);
    //     cv::namedWindow("right_corr", cv::WINDOW_NORMAL);
    //     cv::imshow("left_corr", data.left_corr);
    //     cv::imshow("right_corr", data.right_corr);
    //     cv::waitKey(1);
    // }
    // if (!data.left_corr.empty() && !data.right_corr.empty()) {
    //     keyboard.add_image(data.left_corr, "left_corr");
    //     keyboard.add_image(data.right_corr, "right_corr");
    // }
    // get_time(data);
}

void bi_recognize(DataInThreads& data)
{
    yolov8_left->dispart_calculate(data, LEFT);
    yolov8_right->dispart_calculate(data, RIGHT);
    // yolov8_left->deal_stereo_roi(data, LEFT);
    // yolov8_right->deal_stereo_roi(data, RIGHT);
    // get_time(data);
    //  cv::namedWindow("left_yolo", cv::WINDOW_NORMAL);
    //  cv::namedWindow("right_yolo", cv::WINDOW_NORMAL);
    //  cv::imshow("left_yolo", yolov8_left->res);
    //  cv::imshow("right_yolo", yolov8_right->res);
    // cv::waitKey(1);

    if(data.z>0){
		if(transformation.calculateTransform_ONEPOINT(data.x, data.y, data.z, data.left_timestamp))
		    transformation.assignXYZAndTimestampToExternalData(data);		
	}

    // if(data.y > 0){
        
    
    // // RCLCPP_INFO(node_subscriber->get_logger(), "[%f, %f, %f, %f, %f, %f, %lu]", 
    // //                 lidardata.x, lidardata.y, lidardata.z, lidardata.roll, lidardata.pitch, lidardata.yaw, lidardata.t);
    // // std::cout << "原始_XYZ:" << "(" << data.x << "," << data.y << "," << data.z << ")" << std::endl;
    // int szj = transformation.calculateLatestData(data.x, data.y, data.z, 666, data.left_timestamp);
    // data.x=transformation.TransformedData.x;
    // data.y=transformation.TransformedData.y;
    // data.z=transformation.TransformedData.z;
    // // data.left_timestamp = transformation.TransformedData.t;
    // // std::cout << "新_XYZ:" << "(" << data.x << "," << data.y << "," << data.z << ")" << std::endl;
    // // std::cout << szj << std::endl;
    // }
}

void bi_publish(DataInThreads& data) {
    float v_x, v_y, v_z;
    int fake_fps;
    calculator.calculateLatestFPS(fake_fps, data.left_timestamp);
    calculator.calculateLatestRate(v_x, v_y, v_z, data.x, data.y, data.z, data.left_timestamp);
   if (data.z >= 0 && data.y > 0) 
    {
        calculator.empty_count = 0;
        calculator.addData(data.x, data.y, data.z, data.left_timestamp);
        calculator.printRecorder(data.left_timestamp, data.x, data.y, data.z, v_x, v_y, v_z, fake_fps);
        // std::cout << "Publish_XYZ:" << "(" << data.x << "," << data.y << "," << data.z << ")" << std::endl;
        // std::cout << "Publish_VxVyVz:" << "(" << v_x << "," << v_y << "," << v_z << ")" << std::endl;
        // if (300<data.y&&data.y<1500)
        //     calculator.Compensation_flag = true;
        // else
        //     calculator.Compensation_flag = false;
        node_publisher->publish_ball_info(data.left_timestamp, data.x, data.y, data.z + 100, v_x, v_y, v_z);
    }
    node_publisher->record_ball_info(data.left_timestamp, data.x, data.y, data.z, v_x, v_y, v_z);
    // else if ( calculator.Compensation_flag && calculator.empty_count < calculator.empty_limit) {
    //     calculator.calculateEmptydata(data.x, data.y, data.z, data.left_timestamp, v_x, v_y, v_z);
    //     fake_fps = -1;
    //     calculator.addData(data.x, data.y, data.z, data.left_timestamp);
    //     calculator.printRecorder(data.left_timestamp, data.x, data.y, data.z, v_x, v_y, v_z, fake_fps);
    // }
    // else {
        // fake_fps = 0;
        // calculator.printRecorder(data.left_timestamp, data.x, data.y, data.z, -1, -1, -1, fake_fps);
    // }
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc,argv);
    node_publisher = std::make_shared<BinocularCameraNode>();
    node_subscriber = std::make_shared<BINO_Subscriber>(transformation);
    signal(SIGINT, sigint_handler);
    signal(SIGTERM, sigint_handler);
    signal(SIGKILL, sigint_handler);
    cudaSetDevice(0);

    // const std::string modelPathDepth = "/home/pswaction/Action/CameraCode/binocular_camera/modejson/rt_model_simplified.engine";
    const std::string engine_file_path{"/home/action/code/2026_Volleyball_PC/src/binocular_camera/modejson/v11s_2617_fp16.engine"};
    //    const std::string engine_file_path{"/home/action/code/2026_Volleyball_PC/src/binocular_camera/modejson/best_11n_0426.engine"};
 
    // igevpp = new IGEV(modelPathDepth);
    // igevpp->make_pipe(true);
    yolov8_left = new YOLOv8(engine_file_path);
    yolov8_left->make_pipe(true);
    yolov8_right = new YOLOv8(engine_file_path);
    yolov8_right->make_pipe(true);
    // yolov8_l515 = new YOLOv8(engine_file_path);
    // yolov8_l515->make_pipe(true);

    std::thread subscriberThread = std::thread([&](){
        rclcpp::spin(node_subscriber);
    });

    // if (!pipe666) {
        // std::cerr << "Failed to open pipe to Python script" << std::endl;
    // }
    {
        // Timer timer(std::chrono::milliseconds(1000), get_fps);
        // // timer.start();
        AutoThread<DataInThreads> update_thread(nullptr, &update_preprocess, bi_update, should_exit);
        AutoThread<DataInThreads> preprocess_thread(&update_preprocess, &preprocess_recognize, bi_preprocess, should_exit);
        AutoThread<DataInThreads> recognize_thread(&preprocess_recognize, &publishwithROS, bi_recognize, should_exit);
        AutoThread<DataInThreads> publish_thread(&publishwithROS, nullptr, bi_publish, should_exit);

        // AutoThread<DataInThreads> update_thread(nullptr, &update_preprocess, bi_update, should_exit);
        // AutoThread<DataInThreads> preprocess_thread(&update_preprocess, &preprocess_recognize, bi_preprocess, should_exit);
        // AutoThread<DataInThreads> recognize_thread(&preprocess_recognize, nullptr, bi_recognize, should_exit);
        // AutoThread<DataInThreads> depth_thread(&recognize_depth, nullptr, bi_depth, should_exit);
        while(!should_exit.load())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    rclcpp::shutdown();

    if (subscriberThread.joinable())
    {
        subscriberThread.join();
    }

    node_subscriber.reset();
    node_publisher.reset();
    
    
    //释放资源
    delete yolov8_left;
    delete yolov8_right;
    // delete calculator;
    // delete yolov8_l515;
    // delete igevpp;
    cv::destroyAllWindows();
    // 发送退出命令
    // fprintf(pipe666, "STOP\n");
    // fflush(pipe666);
    // 关闭管道
    // pclose(pipe666);

    //关闭ROS2
    return 0;
}
