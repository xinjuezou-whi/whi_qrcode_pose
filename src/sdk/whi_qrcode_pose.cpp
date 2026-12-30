/******************************************************************
QR code pose detection interface under ROS 2

Features:
- instance image source according to configure
- xxx

Written by Xinjue Zou, xinjue.zou.whi@gmail.com

Apache License Version 2.0, check LICENSE for more information.
All text above must be included in any redistribution.

******************************************************************/
#include "whi_qrcode_pose/whi_qrcode_pose.h"
#include "whi_qrcode_pose/whi_v4l_device.h"
#include "whi_qrcode_pose/whi_images_from_path.h"
#include "whi_qrcode_pose/whi_images_from_topic.h"
#include "whi_qrcode_pose/whi_stream.h"

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <angles/angles.h>

#include <opencv2/opencv.hpp>

namespace whi_qrcode_pose
{
    QrcodePose::QrcodePose(std::shared_ptr<rclcpp::Node>& NodeHandle)
        : node_handle_(NodeHandle)
    {
        init();
    }

    QrcodePose::~QrcodePose()
    {
        terminated_.store(true);
        if (th_streaming_.joinable())
        {
            th_streaming_.join();
        }
    }

    void QrcodePose::init()
    {
        // params
        node_handle_->declare_parameter<std::string>("camera_frame_id", std::string("camera"));
        camera_frame_id_ = node_handle_->get_parameter("camera_frame_id").as_string();
        node_handle_->declare_parameter<std::string>("base_frame_id", std::string());
        base_frame_id_ = node_handle_->get_parameter("base_frame_id").as_string();
        node_handle_->declare_parameter<std::vector<double>>("qrcode_to_virtual.translation", std::vector<double>());
        auto translation = node_handle_->get_parameter("qrcode_to_virtual.translation").as_double_array();
        node_handle_->declare_parameter<std::vector<double>>("qrcode_to_virtual.rotation", std::vector<double>());
        auto rotation = node_handle_->get_parameter("qrcode_to_virtual.rotation").as_double_array();
        if ((!translation.empty() && !areAllZeros(translation)) || (!rotation.empty() && !areAllZeros(rotation)))
        {
            t_qrcode_virtual = std::make_shared<Eigen::Isometry3d>(Eigen::Isometry3d::Identity());
            if (translation.size() < 3)
            {
                translation.resize(3, 0.0);
            }
            if (rotation.size() < 3)
            {
                rotation.resize(3, 0.0);
            }
            t_qrcode_virtual->translation() << translation[0], translation[1], translation[2];
            Eigen::AngleAxisd roll(angles::from_degrees(rotation[0]), Eigen::Vector3d::UnitX());
            Eigen::AngleAxisd pitch(angles::from_degrees(rotation[1]), Eigen::Vector3d::UnitY());
            Eigen::AngleAxisd yaw(angles::from_degrees(rotation[2]), Eigen::Vector3d::UnitZ());
            t_qrcode_virtual->linear() = (yaw * pitch * roll).toRotationMatrix();
        }
        node_handle_->declare_parameter<double>("transform_timeout", 0.5);
        transform_timeout_ = node_handle_->get_parameter("transform_timeout").as_double();
        node_handle_->declare_parameter<bool>("show_source_image", show_source_image_);
        show_source_image_ = node_handle_->get_parameter("show_source_image").as_bool();
        node_handle_->declare_parameter<bool>("show_detected_image", show_detected_image_);
        show_detected_image_ = node_handle_->get_parameter("show_detected_image").as_bool();
        node_handle_->declare_parameter<bool>("activated_default", activated_);
        activated_ = node_handle_->get_parameter("activated_default").as_bool();
        node_handle_->declare_parameter<std::string>("intrinsic_unit", std::string("millimeter")); // meter and millimeter
        auto unit = node_handle_->get_parameter("intrinsic_unit").as_string();
        intrinsic_unit_unit_scale_ = unit == "millimeter" ? 1.0 : 0.001;

        /// camera
        node_handle_->declare_parameter<std::string>("source", std::string("topic")); // topic, device, path
        auto imgSouce = node_handle_->get_parameter("source").as_string();
        std::shared_ptr<WhiCamera> camera(nullptr);
        if (imgSouce == "topic")
        {
            node_handle_->declare_parameter<std::string>(imgSouce + ".img_topic", std::string("image"));
            auto imgTopic = node_handle_->get_parameter(imgSouce + ".img_topic").as_string();
            camera = std::make_shared<images_from_topic::ImageTopicDevice>(imgSouce, node_handle_, imgTopic);
        }
        else if (imgSouce == "device")
        {
            node_handle_->declare_parameter<std::string>(imgSouce + ".cam_device", std::string(""));
            auto camDevice = node_handle_->get_parameter(imgSouce + ".cam_device").as_string();
            camera = std::make_shared<v4l2_camera::V4l2CameraDevice>(imgSouce, camDevice);
        }
        else if (imgSouce == "path")
        {
            node_handle_->declare_parameter<std::string>(imgSouce + ".imgPath", std::string(""));
            auto imgPath = node_handle_->get_parameter(imgSouce + ".imgPath").as_string();
            camera = std::make_shared<images_from_path::ImagePathDevice>(imgSouce, imgPath);
        }
        else if (imgSouce == "stream")
        {
            node_handle_->declare_parameter<std::string>(imgSouce + ".url", std::string(""));
            auto url = node_handle_->get_parameter(imgSouce + ".url").as_string();
            camera = std::make_shared<ip_stream::StreamDevice>(imgSouce, url);
        }
        else
        {
            RCLCPP_FATAL_STREAM(node_handle_->get_logger(), "\033[1;31m" <<
                "Failed to create the camera instance with type: " << imgSouce << "\033[0m");
            return;
        }
        if (camera)
        {
            node_handle_->declare_parameter<std::vector<double>>("intrinsic_projection", std::vector<double>());
            std::vector<double> intrinsicProjection = node_handle_->get_parameter("intrinsic_projection").as_double_array();

            std::vector<double> intrinsicDistortion;
            try
            {
                node_handle_->declare_parameter<std::vector<double>>("intrinsic_distortion", std::vector<double>());
                intrinsicDistortion = node_handle_->get_parameter("intrinsic_distortion").as_double_array();
                if (intrinsicDistortion.empty())
                {
                    intrinsicDistortion.resize(4, 0.0);
                    RCLCPP_WARN_STREAM(node_handle_->get_logger(), "\033[1;33m" <<
                        "cannot find param intrinsic_distortion" << " using default 0.0 size 4" << "\033[0m");
                }
            }
            catch (const rclcpp::exceptions::InvalidParameterTypeException& e)
            {
                intrinsicDistortion.resize(4, 0.0);
                RCLCPP_WARN_STREAM(node_handle_->get_logger(), "\033[1;33m" <<
                    e.what() << " using default 0.0 size 4" << "\033[0m");
            }

            camera->setIntrinsicProjection(intrinsicProjection);
            camera->setIntrinsicDistortion(intrinsicDistortion);
        }
        // code type
        node_handle_->declare_parameter<std::string>("type", std::string(codeType[TYPE_QR]));
        code_type_ = node_handle_->get_parameter("type").as_string();
        std::transform(code_type_.begin(), code_type_.end(), code_type_.begin(),
            [](unsigned char c) { return std::tolower(c); });
        if (code_type_ == codeType[TYPE_QR])
        {
            node_handle_->declare_parameter<double>("qr.marker_side_length", marker_side_length_qr_);
            marker_side_length_qr_ = node_handle_->get_parameter("qr.marker_side_length").as_double();
        }
        else if (code_type_ == codeType[TYPE_ARUCO])
        {
            node_handle_->declare_parameter<std::string>("aruco.dictionary", std::string("DICT_4X4_50"));
            auto dict = node_handle_->get_parameter("aruco.dictionary").as_string();
            std::map<std::string, int> mapDict
            {
				{"DICT_4X4_50", cv::aruco::DICT_4X4_50},
                {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
                {"DICT_4X4_250", cv::aruco::DICT_4X4_250},
                {"DICT_4X4_1000", cv::aruco::DICT_4X4_1000},
				{"DICT_5X5_50", cv::aruco::DICT_5X5_50},
                {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
                {"DICT_5X5_250", cv::aruco::DICT_5X5_250},
                {"DICT_5X5_1000", cv::aruco::DICT_5X5_1000},
				{"DICT_6X6_50", cv::aruco::DICT_6X6_50},
                {"DICT_6X6_100", cv::aruco::DICT_6X6_100},
                {"DICT_6X6_250", cv::aruco::DICT_6X6_250},
                {"DICT_6X6_1000", cv::aruco::DICT_6X6_1000},
				{"DICT_7X7_50", cv::aruco::DICT_7X7_50},
                {"DICT_7X7_100", cv::aruco::DICT_7X7_100},
                {"DICT_7X7_250", cv::aruco::DICT_7X7_250},
                {"DICT_7X7_1000", cv::aruco::DICT_7X7_1000}
			};
            dictionary_ = cv::aruco::DICT_4X4_50;
            if (auto search = mapDict.find(dict); search != mapDict.end())
            {
                dictionary_ = mapDict[dict];
            }

            node_handle_->declare_parameter<double>("aruco.marker_side_length", marker_side_length_aruco_);
            marker_side_length_aruco_ = node_handle_->get_parameter("aruco.marker_side_length").as_double();
            node_handle_->declare_parameter<int>("aruco.min_marker_perimeter", min_marker_perimeter_);
            min_marker_perimeter_ = node_handle_->get_parameter("aruco.min_marker_perimeter").as_int();
        }

        node_handle_->declare_parameter<int>("count_to_publish", 5);
        publish_count_ = node_handle_->get_parameter("count_to_publish").as_int();
        estimate_count_ = publish_count_;

        // publish
        pub_ = node_handle_->create_publisher<geometry_msgs::msg::PoseStamped>("qrcode_pose", 10);
        // service
        service_ = node_handle_->create_service<whi_interfaces::srv::WhiSrvQrcode>("qrcode_pose",
            std::bind(&QrcodePose::onServiceQrcode, this, std::placeholders::_1, std::placeholders::_2));
        service_activate_ = node_handle_->create_service<std_srvs::srv::SetBool>("qrcode_activate",
            std::bind(&QrcodePose::onServiceActivate, this, std::placeholders::_1, std::placeholders::_2));
        service_transform_ = node_handle_->create_service<whi_interfaces::srv::WhiSrvSetArray>("qrcode_virtual_transform",
            std::bind(&QrcodePose::onServiceTransform, this, std::placeholders::_1, std::placeholders::_2));

        if (!base_frame_id_.empty() && base_frame_id_ != camera_frame_id_)
        {
            tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(node_handle_->get_clock());
            tf2_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf2_buffer_, node_handle_, true);
        }

        streaming(camera);

        // spinner
        double frequency(10.0);
        try
        {
            node_handle_->declare_parameter<double>("frequency", frequency);
            frequency = node_handle_->get_parameter("frequency").as_double();
        }
        catch (const rclcpp::exceptions::InvalidParameterTypeException& e)
        {
            RCLCPP_WARN_STREAM(node_handle_->get_logger(), "\033[1;33m" <<
                e.what() << " using default " << frequency <<  " Hz" << "\033[0m");
        }
        auto period = std::chrono::duration<double>(1.0 / frequency);
        non_realtime_loop_ = node_handle_->create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            std::bind(&QrcodePose::update, this));
    }

    void QrcodePose::update()
    {
        static rclcpp::Time lastTime = node_handle_->get_clock()->now();
        auto currentTime = node_handle_->get_clock()->now();
        rclcpp::Duration elapsedTime = currentTime - lastTime;
        lastTime = currentTime;

        // TODO
#ifdef DEBUG
    std::cout << "elapsed " << elapsedTime.seconds() << std::endl;
#endif
    }

    void QrcodePose::streaming(std::shared_ptr<WhiCamera> Camera)
    {
        if (!Camera)
        {
            return;
        }

        if (!Camera->open())
        {
            RCLCPP_WARN_STREAM(node_handle_->get_logger(), "\033[1;33m" <<
                "Failed to open the camera of type " << Camera->getCameraType() << "\033[0m");
            return;
        }
        Camera->start();

        th_streaming_ = std::thread
        {
            [this, Camera]() -> void
            {
                while (!terminated_.load())
                {
                    auto img = Camera->capture();
                    if (!img)
                    {
                        // Failed capturing image, assume it is temporarily and continue a bit later
                        std::this_thread::sleep_for(std::chrono::milliseconds(10));
                        continue;
                    }
                    if (show_source_image_)
                    {
                        cv::imshow("source image", *img);
                        cv::waitKey(1);
                    }

                    if (activated_)
                    {
                        auto projection = Camera->getIntrinsicProjection();
                        float camVec[9] = { projection[0], 0.0 , projection[2],
                            0.0, projection[1], projection[3],
                            0.0, 0.0, 1.0 };
                        cv::Mat cameraMatrix(3, 3, CV_32F, camVec);
                        auto distortion = Camera->getIntrinsicDistortion();
                        if (distortion.size() != 4 &&
                            distortion.size() != 5 &&
                            distortion.size() != 8 &&
                            distortion.size() != 12 &&
                            distortion.size() != 14)
                        {
                            RCLCPP_WARN_STREAM(node_handle_->get_logger(), "\033[1;33m" <<
                                "distortion element number " << distortion.size() << " doesn't meet 4, 5, 8, 12, or 14" << "\033[0m");
                        }
                        cv::Mat distortionCoeffs(distortion, true);

                        if (code_type_ == codeType[TYPE_QR])
                        {
                            cv::QRCodeDetector detecter;
                            cv::Mat corners;
                            if (detecter.detect(*img, corners))
                            {
#ifdef DEBUG
    std::cout << "code corners " << corners << std::endl;
    cv::circle(*img, cv::Point2i(int(corners.at<float>(0, 0)), int(corners.at<float>(0, 1))), 5, cv::Scalar(0, 0, 255), 10);
    cv::circle(*img, cv::Point2i(int(corners.at<float>(0, 2)), int(corners.at<float>(0, 3))), 5, cv::Scalar(0, 255, 0), 10);
    cv::circle(*img, cv::Point2i(int(corners.at<float>(0, 4)), int(corners.at<float>(0, 5))), 5, cv::Scalar(255, 0, 0), 10);
    cv::circle(*img, cv::Point2i(int(corners.at<float>(0, 6)), int(corners.at<float>(0, 7))), 5, cv::Scalar(255, 255, 0), 10);
#endif
                                // set coordinate system
                                // detected corner ordered as top-left, top-right, bottom-right, bottom-left
                                // *---------*
                                //  ---------
                                //      y                            
                                //      |_x 
                                //  --------- 
                                // *---------*
                                // if the frame is specified at the center of code like above figure, then the points have following coords:
                                double length = 0.061;
                                cv::Mat objPoints(4, 1, CV_32FC3);
                                objPoints.ptr<cv::Vec3f>(0)[0] = cv::Vec3f(-marker_side_length_qr_/2.f, marker_side_length_qr_/2.f, 0);
                                objPoints.ptr<cv::Vec3f>(0)[1] = cv::Vec3f(marker_side_length_qr_/2.f, marker_side_length_qr_/2.f, 0);
                                objPoints.ptr<cv::Vec3f>(0)[2] = cv::Vec3f(marker_side_length_qr_/2.f, -marker_side_length_qr_/2.f, 0);
                                objPoints.ptr<cv::Vec3f>(0)[3] = cv::Vec3f(-marker_side_length_qr_/2.f, -marker_side_length_qr_/2.f, 0);

                                cv::Mat rvec, tvec;
                                try
                                {
                                    codes_ = detecter.decode(*img, corners);
                                    if (cv::solvePnP(objPoints, corners, cameraMatrix, distortionCoeffs,
                                        rvec, tvec))
                                    {
                                        cv::solvePnPRefineLM(objPoints, corners, cameraMatrix, distortionCoeffs,
                                            rvec, tvec);

                                        if (estimate_count_ > 0)
                                        {
                                            rotations_.push_back(rvec);
                                            translations_.push_back(tvec);

                                            if (rotations_.size() >= estimate_count_)
                                            {
                                                estimate();
                                                transformVirtual2CameraFrame();
                                                transform2BaseFrame();
                                                estimated_pose_.header.stamp = node_handle_->get_clock()->now();
                                                pub_->publish(estimated_pose_);

                                                translations_.clear();
                                                rotations_.clear();
                                                cv_.notify_all();
                                            }
                                        }
                                        if (show_detected_image_)
                                        {
                                            cv::drawFrameAxes(*img, cameraMatrix, distortionCoeffs, rvec, tvec,
                                                length, 8);

                                            cv::imshow("with coordinate", *img);
                                            images_from_path::ImagePathDevice* dev =
                                                dynamic_cast<images_from_path::ImagePathDevice*>(Camera.get());
                                            cv::waitKey(dev == nullptr ? 1 : 0);
                                        }
                                    }
                                }
                                catch (const std::exception& e)
                                {
                                    RCLCPP_WARN_STREAM(node_handle_->get_logger(), "\033[1;33m" <<
                                        "failed to solvePnp problem with: " << e.what() << "\033[0m");
                                }
                            }
                        }
                        else if (code_type_ == codeType[TYPE_ARUCO])
                        {
                            cv::aruco::DetectorParameters detectorParams = cv::aruco::DetectorParameters();
                            detectorParams.minMarkerPerimeterRate = double(min_marker_perimeter_) / std::max(img->rows, img->cols);
                            cv::aruco::Dictionary dictionary = cv::aruco::getPredefinedDictionary(dictionary_);
                            cv::aruco::ArucoDetector detector(dictionary, detectorParams);
                            std::vector<int> markerIds;
                            std::vector<std::vector<cv::Point2f>> cornersList, rejectedCandidates;
                            detector.detectMarkers(*img, cornersList, markerIds, rejectedCandidates);

                            if (!markerIds.empty())
                            {
                                // set coordinate system
                                // detected corner ordered as top-left, top-right, bottom-right, bottom-left
                                // *---------*
                                //  ---------
                                //      y                            
                                //      |_x 
                                //  --------- 
                                // *---------*
                                // if the frame is specified at the center of code like above figure, then the points have following coords:
                                cv::Mat objPoints(4, 1, CV_32FC3);
                                objPoints.ptr<cv::Vec3f>(0)[0] = cv::Vec3f(-marker_side_length_aruco_/2.f, marker_side_length_aruco_/2.f, 0);
                                objPoints.ptr<cv::Vec3f>(0)[1] = cv::Vec3f(marker_side_length_aruco_/2.f, marker_side_length_aruco_/2.f, 0);
                                objPoints.ptr<cv::Vec3f>(0)[2] = cv::Vec3f(marker_side_length_aruco_/2.f, -marker_side_length_aruco_/2.f, 0);
                                objPoints.ptr<cv::Vec3f>(0)[3] = cv::Vec3f(-marker_side_length_aruco_/2.f, -marker_side_length_aruco_/2.f, 0);

                                size_t markers = markerIds.size();
                                std::vector<cv::Vec3d> rvecs(markers), tvecs(markers);
                                // calculate pose for each marker
                                for (size_t i = 0; i < markers; ++i)
                                {
                                    if (cv::solvePnP(objPoints, cornersList.at(i), cameraMatrix, distortionCoeffs,
                                        rvecs.at(i), tvecs.at(i)))
                                    {
                                        cv::solvePnPRefineLM(objPoints, cornersList.at(i), cameraMatrix, distortionCoeffs,
                                            rvecs.at(i), tvecs.at(i));

                                        if (estimate_count_ > 0 && i == 0) // one marker supported so far
                                        {
                                            codes_ = std::to_string(markerIds.at(i));

                                            cv::Mat matRot(1, 3, CV_64F);
                                            for (int j = 0; j < 3; ++j)
                                            {
                                                matRot.at<double>(0, j) = rvecs.at(i)[j];
                                            }
                                            rotations_.push_back(matRot);
                                            cv::Mat matTrans(1, 3, CV_64F);
                                            for (int j = 0; j < 3; ++j)
                                            {
                                                matTrans.at<double>(0, j) = tvecs.at(i)[j];
                                            }
                                            translations_.push_back(matTrans);
#ifdef DEBUG
    std::cout << "rvecs 0:" << rvecs.at(i) << std::endl;
    std::cout << "matRot:" << rotations_.back() << std::endl;
    std::cout << "tvecs 0:" << tvecs.at(i) << std::endl;
    std::cout << "matTrans:" << translations_.back() << std::endl;
#endif

                                            if (rotations_.size() >= estimate_count_)
                                            {
                                                estimate();
#ifdef DEBUG
    std::cout << "target relative to camera frame translation x: " << estimated_pose_.pose.position.x <<
        ", y: " << estimated_pose_.pose.position.y << ", z: " << estimated_pose_.pose.position.z << 
        "; orientation x: " << estimated_pose_.pose.orientation.x << ", y: " << estimated_pose_.pose.orientation.y <<
        ", z: " << estimated_pose_.pose.orientation.z << ", w: " << estimated_pose_.pose.orientation.w << std::endl;
    geometry_msgs::msg::PoseStamped target_to_camera;
    target_to_camera.header.frame_id = "camera";
    target_to_camera.pose = estimated_pose_.pose;
    geometry_msgs::msg::PoseStamped target_to_base;
    tf2_buffer_->transform(
        target_to_camera, target_to_base, "base_link", tf2::durationFromSec(0.5));
    std::cout << "target relative to base frame translation x: " << target_to_base.pose.position.x <<
        ", y: " << target_to_base.pose.position.y << ", z: " << target_to_base.pose.position.z <<
        "; orientaion x: " << target_to_base.pose.orientation.x << ", y: " << target_to_base.pose.orientation.y <<
        ", z: " << target_to_base.pose.orientation.z << ", w: " << target_to_base.pose.orientation.w << std::endl;
#endif
                                                transformVirtual2CameraFrame();
                                                transform2BaseFrame();
                                                estimated_pose_.header.stamp = node_handle_->get_clock()->now();
                                                pub_->publish(estimated_pose_);

                                                translations_.clear();
                                                rotations_.clear();
                                                cv_.notify_all();
                                            }
                                        }
                                    }
                                }

                                if (show_detected_image_)
                                {
                                    cv::aruco::drawDetectedMarkers(*img, cornersList, markerIds);
                                    for (size_t i = 0; i < markerIds.size(); ++i)
                                    {
                                        cv::drawFrameAxes(*img, cameraMatrix, distortionCoeffs, rvecs[i], tvecs[i],
                                            marker_side_length_aruco_, 8);
                                    }

                                    cv::imshow("with coordinate", *img);
                                    images_from_path::ImagePathDevice* dev =
                                        dynamic_cast<images_from_path::ImagePathDevice*>(Camera.get());
                                    cv::waitKey(dev == nullptr ? 1 : 0);
                                }
                            }
                        }
                    }
                }
            }
        };
    }

    static geometry_msgs::msg::Quaternion averageQuaternions(const std::vector<geometry_msgs::msg::Quaternion>& Quaternions)
    {
        cv::Mat mat = cv::Mat::zeros(4, 4, CV_64F);
        for (const auto& it : Quaternions)
        {
            double vec[4] = { it.w, it.x, it.y, it.z };
            cv::Mat matRow(1, 4, CV_64F, vec);
            mat += matRow.t() * matRow;
        }
        mat /= double(Quaternions.size());

        // compute eigenvalues and eigenvectors
        cv::Mat eigenValues, eigenVectors;
        cv::eigen(mat, eigenValues, eigenVectors);
        
        geometry_msgs::msg::Quaternion average;
        average.w = eigenVectors.at<double>(0, 0);
        average.x = eigenVectors.at<double>(0, 1);
        average.y = eigenVectors.at<double>(0, 2);
        average.z = eigenVectors.at<double>(0, 3);

#ifdef DEBUG
    std::cout << "eigen vector " << eigenVectors << std::endl;
    std::cout << "average quaternion " << average << std::endl;
#endif
        return average;
    }

    void QrcodePose::estimate()
    {
        // compute the average of positions
        for (const auto& it : translations_)
        {
            estimated_pose_.pose.position.x += it.at<double>(0, 0) * intrinsic_unit_unit_scale_;
            estimated_pose_.pose.position.y += it.at<double>(0, 1) * intrinsic_unit_unit_scale_;
            estimated_pose_.pose.position.z += it.at<double>(0, 2) * intrinsic_unit_unit_scale_;
        }
        estimated_pose_.pose.position.x /= translations_.size();
        estimated_pose_.pose.position.y /= translations_.size();
        estimated_pose_.pose.position.z /= translations_.size();
        translations_.clear();

        // compute the average of quaternions
        std::vector<geometry_msgs::msg::Quaternion> quaternios;
        for (const auto& it : rotations_)
        {
            std::vector<double> vec;
            vec.resize(3);
            vec[0] = it.at<double>(0, 0);
            vec[1] = it.at<double>(0, 1);
            vec[2] = it.at<double>(0, 2);
            cv::Mat rotVec(vec);

            cv::Mat rotMat;
            cv::Rodrigues(rotVec, rotMat);
            // convert to tf2::Matrix3x3
            tf2::Matrix3x3 tf2Rotation(rotMat.at<double>(0, 0), rotMat.at<double>(0, 1), rotMat.at<double>(0, 2),
                rotMat.at<double>(1, 0), rotMat.at<double>(1, 1), rotMat.at<double>(1, 2),
                rotMat.at<double>(2, 0), rotMat.at<double>(2, 1), rotMat.at<double>(2, 2));

            tf2::Transform tf2Transform(tf2Rotation);
            geometry_msgs::msg::Pose poseMsg;
            tf2::toMsg(tf2Transform, poseMsg);

            quaternios.push_back(poseMsg.orientation);
        }
        rotations_.clear();
        estimated_pose_.pose.orientation = averageQuaternions(quaternios);
    }

    void QrcodePose::transformVirtual2CameraFrame()
    {
        if (t_qrcode_virtual)
        {
            Eigen::Isometry3d t_camera_virtual = Eigen::Isometry3d::Identity();
            {
                std::lock_guard lk(mtx_);
                t_camera_virtual.translation() << estimated_pose_.pose.position.x, estimated_pose_.pose.position.y, estimated_pose_.pose.position.z;
                Eigen::Quaterniond q_camera_qrcode(estimated_pose_.pose.orientation.w,
                    estimated_pose_.pose.orientation.x, estimated_pose_.pose.orientation.y, estimated_pose_.pose.orientation.z);
                t_camera_virtual.linear() = q_camera_qrcode.normalized().toRotationMatrix();

                t_camera_virtual = t_camera_virtual * (*t_qrcode_virtual);
            }

            // convert to geometry_msgs::msg::PoseStamped
            estimated_pose_.pose.position.x = t_camera_virtual.translation().x();
            estimated_pose_.pose.position.y = t_camera_virtual.translation().y();
            estimated_pose_.pose.position.z = t_camera_virtual.translation().z();
            Eigen::Quaterniond q_camera_virtual(t_camera_virtual.rotation());
            estimated_pose_.pose.orientation.x = q_camera_virtual.x();
            estimated_pose_.pose.orientation.y = q_camera_virtual.y();
            estimated_pose_.pose.orientation.z = q_camera_virtual.z();
            estimated_pose_.pose.orientation.w = q_camera_virtual.w();
        }
    }

    void QrcodePose::transform2BaseFrame()
    {
        if (tf2_buffer_)
        {
            estimated_pose_.header.frame_id = camera_frame_id_;
            try
            {
                tf2_buffer_->transform(
                    estimated_pose_, estimated_pose_, base_frame_id_, tf2::durationFromSec(transform_timeout_));
            }
			catch (const tf2::TransformException &ex)
			{
                RCLCPP_WARN_STREAM(node_handle_->get_logger(), "\033[1;33m" <<
                    "Failed to transform target pose: " << ex.what() << "\033[0m");
			}
        }
    }

    bool QrcodePose::areAllZeros(const std::vector<double>& Vec)
    {
        for (const auto& it : Vec)
        {
            if (it > 1e-6 || it < -1e-6)
            {
                return false;
            }
        }
        return true;
    }

    bool QrcodePose::onServiceQrcode(const std::shared_ptr<whi_interfaces::srv::WhiSrvQrcode::Request> Request,
	    std::shared_ptr<whi_interfaces::srv::WhiSrvQrcode::Response> Response)
    {
        if (!activated_)
        {
            return false;
        }
        else
        {
            RCLCPP_INFO(node_handle_->get_logger(), "QR pose estimation request recieved");

            estimate_count_ = Request->count; // set the count for service request

            {
                std::unique_lock<std::mutex> lock(mtx_);
                if (cv_.wait_for(lock, std::chrono::seconds(std::max(5, int(1.5 * Request->count)))) == std::cv_status::timeout)
                {
                    estimate_count_ = publish_count_; // restore to the publish count
                    translations_.clear();
                    rotations_.clear();
                    return false;
                }
            }

            // get the code's contents
            Response->code = codes_;

            // estimate
            Response->offset_pose = estimated_pose_;

            // convert to eulers
            tf2::Quaternion q(Response->offset_pose.pose.orientation.x, Response->offset_pose.pose.orientation.y,
                Response->offset_pose.pose.orientation.z, Response->offset_pose.pose.orientation.w);
            Response->eulers.resize(3);
            Response->eulers_degree.resize(Response->eulers.size());
  		    tf2::Matrix3x3(q).getRPY(Response->eulers[0], Response->eulers[1], Response->eulers[2]);
            for (int i = 0; i < Response->eulers.size(); ++i)
            {
                Response->eulers_degree[i] = angles::to_degrees(Response->eulers[i]);
            }

            estimate_count_ = publish_count_; // restore to the publish count

            return true;
        }
    }

    bool QrcodePose::onServiceActivate(const std::shared_ptr<std_srvs::srv::SetBool::Request> Request,
	    std::shared_ptr<std_srvs::srv::SetBool::Response> Response)
    {
        activated_ = Request->data;
        Response->success = true;

        return Response->success;
    }

    bool QrcodePose::onServiceTransform(const std::shared_ptr<whi_interfaces::srv::WhiSrvSetArray::Request> Request,
        std::shared_ptr<whi_interfaces::srv::WhiSrvSetArray::Response> Response)
    {
        if (Request->data.empty())
        {
            Response->success = false;
        }
        else
        {
            std::unique_lock lk(mtx_);
            t_qrcode_virtual = std::make_shared<Eigen::Isometry3d>(Eigen::Isometry3d::Identity());
            std::vector<float> transform = Request->data;
            if (transform.size() < 6)
            {
                transform.resize(6, 0.0);
            }

            t_qrcode_virtual->translation() << transform[0], transform[1], transform[2];
            Eigen::AngleAxisd roll(transform[3], Eigen::Vector3d::UnitX());
            Eigen::AngleAxisd pitch(transform[4], Eigen::Vector3d::UnitY());
            Eigen::AngleAxisd yaw(transform[5], Eigen::Vector3d::UnitZ());
            t_qrcode_virtual->linear() = (yaw * pitch * roll).toRotationMatrix();

            Response->success = true;
        }

        return Response->success;
    }
} // namespace whi_qrcode_pose
