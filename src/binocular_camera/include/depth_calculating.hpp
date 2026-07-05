#ifndef DEPTH_CALCULATING_HPP
#define DEPTH_CALCULATING_HPP

#include <iostream>
#include <math.h>
#include <opencv2/opencv.hpp>
#include <opencv4/opencv2/ximgproc.hpp>
#include <frecord.hpp>
#include <cuda_runtime.h>
#include <opencv2/cudawarping.hpp>
#include "yaw_calibrator.hpp"


using namespace std;
using namespace cv;

class DepthCal
{
public:
    DepthCal();
    ~DepthCal();

    struct CameraIntrinsics {
        double fx, fy, cx, cy;
    };

    bool stereo_correction(const Mat& input_img_l, const Mat& input_img_r);
    bool stereo_correction(const cv::cuda::GpuMat& input_img_l,
                           const cv::cuda::GpuMat& input_img_r,
                           cv::cuda::GpuMat& output_img_l,
                           cv::cuda::GpuMat& output_img_r);
    void dispart_calculate(DataInThreads& data, const cv::Rect2f left_rect, const cv::Rect2f right_rect);
    bool computeWorldCoords(const cv::Rect2f& left_rect, const cv::Rect2f& right_rect,
                            float& x, float& y, float& z) const;
    

    bool stereo_match(const Mat& input_img_l, const Mat& input_img_r, Mat& disparity_matrix, cv::Size& cropped_size);

    inline Mat get_disparity()const{return disparity_matrix;}
    inline Mat get_rectifyImageL()const{return rectifyImageL;}
    inline Mat get_rectifyImageR()const{return rectifyImageR;}
    inline void setYawCalibrator(YawCalibrator* yc) { yaw_calibrator_ = yc; }
    inline cv::cuda::Stream& stream_left(){return stream_left_;}
    inline cv::cuda::Stream& stream_right(){return stream_right_;}

private:
    cv::cuda::Stream stream_left_ , stream_right_;
    // Mat cameraMatrixL = (Mat_<double>(3, 3) <<
    //     1.28047549e+03, 0.00000000e+00, 9.74553934e+02,
    //     0.00000000e+00, 1.28000807e+03, 6.28167690e+02,
    //     0.00000000e+00, 0.00000000e+00, 1.00000000e+00);
    // Mat distCoeffL = (Mat_<double>(1, 5) <<
    //     -1.32236257e-01,  1.65187569e-01,  1.92964412e-04,  1.09900995e-04,  -4.94856026e-02);
    // Mat cameraMatrixR = (Mat_<double>(3, 3) <<
    //     1.27726049e+03, 0.00000000e+00, 9.83666944e+02,
    //     0.00000000e+00, 1.27697193e+03, 6.04971968e+02,
    //     0.00000000e+00, 0.00000000e+00, 1.00000000e+00);
    // Mat distCoeffR = (Mat_<double>(1, 5) <<
    //     -0.12925279,  0.15341732, -0.00061301,  0.00025231, -0.03443668);
    // Mat T = (Mat_<double>(3, 1) <<
    //     -3.01815824e+02,  2.72103676e-01,  -2.42816146e+00);
    // Mat R = (Mat_<double>(3, 3) <<
    //     0.99990196,  0.00556512, -0.01284878,
    //     -0.00552044,  0.9999786,   0.0035102,
    //     0.01286804, -0.00343892,  0.99991129);
    // // // 长基线相机的内参和畸变系数
    // Mat cameraMatrixL = (Mat_<double>(3, 3) <<
    // 1295.69368659247, -0.249392431926061, 974.445283199576,
    //     0.00000000e+00,1294.70482788171, 635.373556539664,
    //     0.00000000e+00, 0.00000000e+00, 1.00000000e+00);
    // Mat distCoeffL = (Mat_<double>(1, 5) <<
    // 0.000720248105628029,  0.0247542015070515,  0.00191361485265664, -0.00175204579465141,  -0.0298542164544139);
    // Mat cameraMatrixR = (Mat_<double>(3, 3) <<
    // 1288.42631029028, -0.333514069827055, 1001.42773200178,
    //     0.00000000e+00, 1287.62253229208, 641.225196296662,
    //     0.00000000e+00, 0.00000000e+00, 1.00000000e+00);
    // Mat distCoeffR = (Mat_<double>(1, 5) <<
    // 0.00295802426236746, 0.0293199036342836, 0.00115728930070334, 0.00278389740386839,  -0.0241036611391068);
    // Mat T = (Mat_<double>(3, 1) <<
    // -940.552789558302,  -13.578015875915,1.78632998799595);
    // Mat R = (Mat_<double>(3, 3) <<
    // 0.999753207985156, -0.0187479632984677, 0.0119179274854266,
    // 0.0186522782893613, 0.999793302842231, 0.00808975317537241,
    // -0.0120671304793144, -0.0078654601887961, 0.999896254067398);

            //60视场角长基线相机的内参和畸变系数
    // Mat cameraMatrixL = (Mat_<double>(3, 3) <<
    // 1681.29545746539, 0.438427129016112, 968.048843199159,
    // 0.00000000e+00, 1681.19672440016, 638.61097657027,
    // 0.00000000e+00, 0.00000000e+00, 1.00000000e+00);
    // Mat distCoeffL = (Mat_<double>(1, 5) <<
    //     -0.0645455285414728, 0.144581263706955, 0.000614640416946377, 0.000329650278893213, 0.0379729280191628);
    // Mat cameraMatrixR = (Mat_<double>(3, 3) <<
    // 1686.75256625558, 0.281619132448517, 981.237235050331,
    //     0.00000000e+00, 1686.04787071508, 638.106322503741,
    //     0.00000000e+00, 0.00000000e+00, 1.00000000e+00);
    // Mat distCoeffR = (Mat_<double>(1, 5) <<
    //     -0.0602659321972884, 0.119778482700243, -0.000412417356282469, 0.000307520372239802, 0.0528254964107533);
    // Mat T = (Mat_<double>(3, 1) <<
    //     -941.865088066798, -3.41862637032822, -2.41630410472667);
    // Mat R = (Mat_<double>(3, 3) <<
    //     0.999998664997665,    0.000712146502379031,    -0.00147066320001261,
    //     -0.000706631064276088,   0.999992728704647,    0.00374742716719003,
    //     0.00147332122353615,    -0.00374638294806379,    0.99999189693686);

    // 图片竖着
    // Mat cameraMatrixL = (Mat_<double>(3, 3) <<
    //     1684.594968138710000,	-0.021595280051845, 	589.866620253720000, 
    //     0.000000000000000, 	1683.593738018190000, 	981.203744385698000, 
    //     0.000000000000000, 	0.000000000000000, 	1.000000000000000 );
    // Mat distCoeffL = (Mat_<double>(1, 5) <<
    //     -0.064915898298053, 	0.124950779754798, 	0.000675648868106, 	-0.000356609794276, 	0.044555984931523);
    // Mat cameraMatrixR = (Mat_<double>(3, 3) <<
    //     1682.634790050870000, 	0.028344056961083, 	578.346893100181000, 
    //     0.000000000000000, 	1682.682825357280000, 	974.664000130795000, 
    //     0.000000000000000, 	0.000000000000000, 	1.000000000000000  );
    // Mat distCoeffR = (Mat_<double>(1, 5) <<
    //     -0.061688036230628, 	0.130869001838099, 	-0.000448109081800, 	-0.000301958436169, 	0.045180421227941);
    // Mat T = (Mat_<double>(3, 1) <<
    //     -940.281176898487000, 	-3.608569412766810, 	-5.756200033913310);
    // Mat R = (Mat_<double>(3, 3) <<
    //     0.999992259804851, 	-0.003934481126564, -0.000013735066336, 
    //     0.003934447968610, 	0.999990458582008, 	-0.001898121209787, 
    //     0.000021203057360, 	0.001898052478055, 	0.999998198471988);
    
        //游龙大井头双木
    // Mat cameraMatrixL = (Mat_<double>(3, 3) <<
    //     1269.55352428323, 0.221114773422529,977.805512160925,
    //     0.00000000e+00,1268.65019193107, 607.46596883006,
    //     0.00000000e+00, 0.00000000e+00, 1.00000000e+00);
    // Mat distCoeffL = (Mat_<double>(1, 5) <<
    // -1.259070409650440E-01, 1.460378313568080E-01,  -6.608074056902450E-04,  -1.134004525408530E-04,  -3.173821158107390E-02
    // );
    // Mat cameraMatrixR = (Mat_<double>(3, 3) <<
    // 1.274624776364600E+03,  3.032535548609690E-01,  9.772289250343060E+02,
    // 0.000000000000000E+00,  1.274160232145230E+03,  6.295836800598380E+02,
    // 0.000000000000000E+00,  0.000000000000000E+00,  1.000000000000000E+00
    // );
    // Mat distCoeffR = (Mat_<double>(1, 5) <<
    // -1.258970502255320E-01, 1.434985943887260E-01,  2.556491412562750E-04,  2.684848968581620E-04,  -2.726922701386860E-02
    // );
    // Mat T = (Mat_<double>(3, 1) <<
    // -9.403362514242680E+02, -7.231006506991730E+00, 4.001996193791650E-01
    // );
    // Mat R = (Mat_<double>(3, 3) <<
    // 9.999592013292810E-01,  -7.973406375349590E-03, -4.245052140921150E-03,
    // 7.966906850074720E-03,  9.999670689102420E-01,  -1.545797626325630E-03,
    // 4.257237619376810E-03,  1.511914624856860E-03,  9.999897949689380E-01
    // );   

    // 架子相机
    Mat cameraMatrixL = (Mat_<double>(3, 3) <<
        1689.449002594780000000,    0.028291711837450200,   583.170281003398000000,
        0.000000000000000000,       1689.372156170620000000,  978.632572532783000000,
        0.000000000000000000,       0.000000000000000000,    1.0000000000000000
    );
    Mat distCoeffL = (Mat_<double>(1, 5) <<
        -0.068149957390269500, 	0.172752060498853000, 	-0.000118120661742637, 	0.000315323070121605, 	-0.039786767090784300 
    );
    Mat cameraMatrixR = (Mat_<double>(3, 3) <<
        1692.763603523440000000, 	0.242049713779637000, 	567.890040505123000000,
        0.000000000000000000, 	1692.231508258970000000, 	973.980719748456000000,
        0.000000000000000000, 	0.000000000000000000, 	    1.000000000000000
    );
    Mat distCoeffR = (Mat_<double>(1, 5) <<
        -0.055052849079158300,  0.091505668142272800, 	0.000197805275360219, 	-0.000142640483783668, 	0.120642920914449000 
    );
    Mat T = (Mat_<double>(3, 1) <<
        -943.632295093666000000, 	-2.502582988309980000, 	-7.819848468729980000 
    );
    Mat R = (Mat_<double>(3, 3) <<
        0.999912032339081000,   0.001297433298159190,   -0.013200160997713300,
        -0.001357250312713360, 	0.999988847449332000, 	-0.004523588016828520,
        0.013194144728528800, 	0.004541106010013730, 	0.999902641711226000 
    );



    Recorder recorder3;
    double baseline = cv::norm(T);
    CameraIntrinsics intrinsics_L;
    CameraIntrinsics intrinsics_R;
    YawCalibrator* yaw_calibrator_ = nullptr;

    const double ball_diameter = 210; // 球的直径，单位mm
    const int imageWidth = 1200; // 原始图像的宽
    const int imageHeight = 1920; // 原始图像的高
    const int blockSize = 9, mindisparity = 0, ndisparities = 64, img_channels = 3; // SGBM中的参数
    Size imageSize = Size(imageWidth, imageHeight);
    Mat Rl, Rr, Pl, Pr, Q;                  // 校正旋转矩阵R，投影矩阵P 重投影矩阵Q
    Rect validROIL, validROIR;              // 图像校正之后，会对图像进行裁剪，这里的validROI就是指裁剪之后的区域
    Mat mapLx, mapLy, mapRx, mapRy;         // 映射表
    Mat rectifyImageL, rectifyImageR;       // 矫正后的图像
    Mat disparity_matrix;                   // 计算出的视差矩阵

    cv::cuda::GpuMat cu_mapRx, cu_mapRy, cu_mapLx, cu_mapLy;         //cuda加速的映射表
    cv::cuda::GpuMat srcGpuMatL_, srcGpuMatR_;
    cv::cuda::GpuMat dstGpuMatL_, dstGpuMatR_;

    void calculate_remapping_matrix(Size imageSize);
    void saveErrorImages(const cv::cuda::GpuMat& left, const cv::cuda::GpuMat& right,
                         uint64_t timestamp);
    CameraIntrinsics getIntrinsics(const cv::Mat& K) {
    return {
        K.at<double>(0, 0),
        K.at<double>(1, 1),
        K.at<double>(0, 2),
        K.at<double>(1, 2)};
    }

};

#endif
