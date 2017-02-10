#ifndef _bigman_OPTFLOW_H
#define _bigman_OPTFLOW_H

#include <iostream>
#include <fstream>
#include <string>
#include <Eigen/Dense>
#include <Eigen/Core>
#include <Eigen/src/Core/DenseBase.h>
#include "ros/ros.h"
#include "std_msgs/String.h"
#include "std_msgs/Float64.h"
#include <std_msgs/Float64MultiArray.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Image.h>
#include <std_srvs/Empty.h>
#include <sstream>
#include <iostream>
#include <urdf/model.h>
#include <rbdl/rbdl_config.h>
#include <rbdl/rbdl.h>
#include <rbdl/Model.h>
#include <rbdl/addons/urdfreader/urdfreader.h>
#include <rbdl/Joint.h>
#include <map>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>
//#include <pcl_pixpnt_viewer.hpp>
#include <pcl/visualization/cloud_viewer.h>
#include <pcl/common/time.h>

using namespace RigidBodyDynamics;
using namespace Eigen;
using namespace cv;

static const std::string OPENCV_WINDOW = "Optical Flow";

typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image,
        sensor_msgs::PointCloud2> NoCloudSyncPolicy;
typedef message_filters::Subscriber<sensor_msgs::Image> cam_image_sub_;
typedef message_filters::Subscriber<sensor_msgs::PointCloud2> cam_depth_sub_;


class bigman_optflow
{
private:
    // Nodel handle
    ros::NodeHandle n;
    image_transport::ImageTransport it_;
    image_transport::Subscriber image_sub_;

    //image_transport::Publisher image_pub_;

    // Subscribers
    ros::Subscriber sub1, sub2; // sub3, sub4, sub5, sub6, sub7, sub8;


    // Publishers
    ros::Publisher pub1, pub2, pub3;

    // Services
    ros::ServiceClient pause_Sim;
    

    // Sensor msgs   
    sensor_msgs::ImageConstPtr cam_img;
    sensor_msgs::PointCloud2ConstPtr cam_pcl;



    Model rob_mod;
    VectorXd Q, Qd, Qdd;
    Vector3d ptVel;
    std_msgs::Float64 msg1, msg2;
    double dt,t1,t2,pixel_size;

    Mat gray, prevGray, opt_image;
    std::vector<cv::Point2f> points[2];
    int MAX_COUNT;
    int dt_count, qrate;

    bool needToInit;




public:

    message_filters::Subscriber<sensor_msgs::Image> *cam_image_;
    message_filters::Subscriber<sensor_msgs::PointCloud2> *cam_depth_;
    message_filters::Synchronizer<NoCloudSyncPolicy> *no_cloud_sync_;

      bigman_optflow(Model model0);
      ~bigman_optflow();
      void init_Param();
      void init_Subs();
      void init_Pubs();
      void init_Srvs();
      void Init();     
      void Publish_data();
      void print_Vec(const char* filename, const VectorXf &vec2);
      void UpdateSim_timestep();
      void OptFlow_image();
      void cam_Callback(const sensor_msgs::ImageConstPtr &msg_img);
      void camsync_Callback(const sensor_msgs::ImageConstPtr &_cam_image, const sensor_msgs::PointCloud2ConstPtr &_cam_depth);
      void msg_sync();
      void pixelto3Dpoint(const sensor_msgs::PointCloud2ConstPtr &_cam_depth, const MatrixXf &pix_uv, const MatrixXf &Ppix_uv, MatrixXf &point3D );

};
#endif
