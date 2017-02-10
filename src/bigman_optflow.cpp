#include <bigman_optflow.h>
#include "opencv2/video/tracking.hpp"
//#include <message_filters/subscriber.h>
//#include <message_filters/time_synchronizer.h>
//#include <message_filters/sync_policies/approximate_time.h>
//#include <pcl_pixpnt_viewer.hpp>
#include "opencv2/imgproc/imgproc.hpp"
#include "opencv2/highgui/highgui.hpp"

#include <iostream>
#include <ctype.h>

using namespace cv;
using namespace std;



bigman_optflow::bigman_optflow(Model model0):it_(n)
{
    rob_mod = model0;
    Q = VectorXd::Zero(rob_mod.dof_count);
    Qd = VectorXd::Zero(rob_mod.dof_count);
    Qdd = VectorXd::Zero(rob_mod.dof_count);

    cv::namedWindow(OPENCV_WINDOW,WINDOW_NORMAL);


    MAX_COUNT = 50;
    pixel_size = 0.264; // in mm
    needToInit = true;
    qrate = 30;


}

bigman_optflow::~bigman_optflow()
{
    cv::destroyWindow(OPENCV_WINDOW);

    delete cam_image_;
    delete cam_depth_;
    delete no_cloud_sync_;
}

void bigman_optflow::Init()
{
    init_Param();
    init_Subs();
    init_Pubs();
    init_Srvs();
}

void bigman_optflow::init_Param()
{
    dt_count = 1;
    dt = 0.001;
    t1 = 0;
    qrate = 10;

}

void bigman_optflow::init_Pubs()
{
    pub1 = n.advertise<std_msgs::Float64>("walkman/real_cam/pixel_x", 1);
    pub2 = n.advertise<std_msgs::Float64>("walkman/real_cam/pixel_y", 1);
    pub3 = n.advertise<std_msgs::Float64>("walkman/real_cam/pixel_z", 1);
    //image_pub_ = it_.advertise("/image_converter/output_video", 1);
}

void bigman_optflow::init_Subs()
{
    //sub1 = n.subscribe("bigman/camera1/image_raw", 1, &bigman_optflow::cam_Callback, this);
    //image_sub_ = it_.subscribe("multisense/camera/left/image_raw", 1, &bigman_optflow::cam_Callback, this);
// For real robot
    //sub1 = n.subscribe("camera/rgb/image_rect_color",1,&bigman_optflow::test_Callback,this);
    //sub2 = n.subscribe("camera/depth_registered/points",1,&bigman_optflow::test_Callback2,this);

    /*message_filters::Subscriber<sensor_msgs::Image> cam_image(n,"camera/rgb/image_rect_color",1);
    message_filters::Subscriber<sensor_msgs::PointCloud2> cam_depth(n,"camera/depth_registered/points",1);
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image,
            sensor_msgs::PointCloud2> NoCloudSyncPolicy;
    message_filters::Synchronizer<NoCloudSyncPolicy>syncSub(NoCloudSyncPolicy(10),cam_image,cam_depth);*/


    //image_sub_ = it_.subscribe("multisense/left/image_color", 1, &bigman_optflow::cam_Callback, this);


    //sub1 = n.subscribe("multisense_sl/camera/left/image_raw", 1, &bigman_optflow::cam_Callback, this);
    //image_sub_ = it_.subscribe("multisense_sl/camera/left/image_raw", 1, &bigman_optflow::cam_Callback, this);
}

void bigman_optflow::init_Srvs()
{
    pause_Sim = n.serviceClient<std_srvs::Empty>("gazebo/pause_physics");
}

void bigman_optflow::Publish_data()
{
  msg1.data = ptVel(0);
  pub1.publish(msg1);
  msg2.data = ptVel(1);
    pub2.publish(msg2);
  msg2.data = ptVel(2);
    pub3.publish(msg2);
}

void bigman_optflow::print_Vec(const char *filename, const VectorXf &vec2)
{
    std::ofstream outfile;
    outfile.open(filename, std::ios_base::app);
   // for(unsigned int i=0;i<vec2.size();i++)
   // {
        outfile << vec2[0]<<" "<<vec2[1]<<"\n";
   // }
}

void bigman_optflow::UpdateSim_timestep()
{
    t2 = ros::Time::now().toSec();
    dt = t2-t1;
    std::cout<<"dt: "<<dt<<std::endl;
    t1=t2;    
}

void bigman_optflow::cam_Callback(const sensor_msgs::ImageConstPtr &msg_img)
{
    cv_bridge::CvImagePtr cv_ptr;
    try
    {
        cv_ptr = cv_bridge::toCvCopy(msg_img, sensor_msgs::image_encodings::BGR8);
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    // Draw an example circle on the video stream
    //if (cv_ptr->image.rows > 60 && cv_ptr->image.cols > 60)
    //  cv::circle(cv_ptr->image, cv::Point(50, 50), 10, CV_RGB(255,0,0));

    // Update GUI Window
    //cv::imshow(OPENCV_WINDOW, cv_ptr->image);
    //cv::waitKey(3);

    // Output modified video stream
    //image_pub_.publish(cv_ptr->toImageMsg());

    opt_image = cv_ptr->image;
    cvtColor(opt_image, gray, COLOR_BGR2GRAY);
    std::cout<<"Gray image size: "<<gray.rows<<"x"<<gray.cols<<std::endl;


    //cv::imshow("Optical Flow",opt_image);
    //cv::waitKey(3);

}

void bigman_optflow::camsync_Callback(const sensor_msgs::ImageConstPtr &_cam_image, const sensor_msgs::PointCloud2ConstPtr &_cam_depth)
{
    //std::cout<<"Enters cam sync callback"<<std::endl;
    cv_bridge::CvImagePtr cv_ptr;
    try
    {
        cv_ptr = cv_bridge::toCvCopy(_cam_image, sensor_msgs::image_encodings::BGR8);
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    opt_image = cv_ptr->image;
    cvtColor(opt_image, gray, COLOR_BGR2GRAY);
    //std::cout<<"Gray image size: "<<gray.rows<<"x"<<gray.cols<<std::endl;
    //cv::imshow("Optical Flow",opt_image);
    //cv::waitKey(3);
    //OptFlow_image(_cam_depth);
    cam_pcl = _cam_depth;
}

void bigman_optflow::OptFlow_image()
{
    std::cout<<"/***************************************** "<<"OptFlow_image"<<"*******************************************************************/"<<std::endl;
    //float tc1 = ros::Time::now().toSec();
    unsigned int npoints = 0;
    static double last = pcl::getTime ();
    static unsigned count = 0;
    //std::cout<<"time spent in pixel3dPoint module (begin): "<<ros::Time::now().toSec()<<std::endl;
    dt_count++;
    TermCriteria termcrit(TermCriteria::COUNT|TermCriteria::EPS,20,0.03);
    Size subPixWinSize(10,10), winSize(31,31);

    MatrixXf fPts;
    MatrixXf pfPts;
    MatrixXf Pts3D;
    Vector2f pvel;
    //std::cout<<"Sim step count: "<<dt_count<<std::endl;
    UpdateSim_timestep();
    if((opt_image.rows>0)&&(opt_image.cols>0))
    {
        std::cout<<"Enters feature loop"<<std::endl;
        //std::cout<<"Status of needToInit: "<<needToInit<<std::endl;
        if( needToInit )
        {
            // automatic initialization
            std::cout<<"Enters initial feature extraction"<<std::endl;
            goodFeaturesToTrack(gray, points[1], MAX_COUNT, 0.01, 10, Mat(), 3, 0, 0.04);
            //if(points[1].size()>0)
            //{
                //needToInit = false;
                std::cout<<"No. of features (extracted): "<<points[1].size()<<std::endl;
                cornerSubPix(gray, points[1], subPixWinSize, Size(-1,-1), termcrit);
            //}
        }

        else if( !points[0].empty() )
        {
            vector<uchar> status;
            vector<float> err;
            if(prevGray.empty())
                gray.copyTo(prevGray);

            std::cout<<"No. of features (previous): "<<points[0].size()<<std::endl;

           // if(points[1].size()>0)
           // {
                calcOpticalFlowPyrLK(prevGray, gray, points[0], points[1], status, err, winSize,
                        3, termcrit, 0, 0.001);
                size_t i, k;
            std::cout<<"No. of features (updated): "<<points[1].size()<<std::endl;
            if(points[1].size()>points[0].size())
                npoints = points[0].size();
            else
                npoints = points[1].size();

                fPts = MatrixXf::Zero(npoints,2);
                pfPts = MatrixXf::Zero(npoints,2);
                Point2f temp1;
                for( i = k = 0; i < npoints; i++)
                {
                    if( !status[i] )
                        continue;
                    temp1 = (points[1][i] - points[0][i])*0.264;
                    //fPts(i,0) =temp1.x/dt; fPts(i,1) =temp1.y/dt;
                    fPts(i,0) = points[1][i].x; fPts(i,1) = points[1][i].y;
                    pfPts(i,0) = points[0][i].x; pfPts(i,1) = points[0][i].y;
                    points[1][k++] = points[1][i];
                    circle( opt_image, points[1][i], 3, Scalar(0,255,0), -1, 8);
                    line(opt_image, points[0][i], points[1][i],Scalar(255,0,0),1,8,0);
                    //cv::circle(opt_image, points[1][i], 10, CV_RGB(255,0,0));
                }
                pvel = fPts.colwise().maxCoeff();
                Pts3D = MatrixXf::Zero(fPts.rows(),3);
                pixelto3Dpoint(cam_pcl,fPts,pfPts,Pts3D);
                std::cout<<"Max velocity: "<<Pts3D.colwise().maxCoeff()<<std::endl;

                ptVel(0) = Pts3D.colwise().maxCoeff()(0);
                ptVel(1) = Pts3D.colwise().maxCoeff()(1);
                ptVel(2) = Pts3D.colwise().maxCoeff()(2);
                points[1].resize(k);
                //print_Vec("real_vision_fr.txt",pvel);

        }
        else
        {
          std::cout<<"Failure of feature tracking !!"<<std::endl;
        }

        needToInit = false;
        cv::imshow("Optical Flow",opt_image);
        cv::waitKey(3);

        std::swap(points[1], points[0]);
        cv::swap(prevGray, gray);

        std_srvs::Empty srv;
        Mat up_opt_image;
        cv::swap(up_opt_image, opt_image);
    }
    else

    {
        std::cout<<"No image available !!"<<std::endl;
    }
    //float tc2 = ros::Time::now().toSec();
    //std::cout<<"time spent in pixel3dPoint module (end): "<<ros::Time::now().toSec()<<std::endl;
    if(++count==30)
    {
        double now = pcl::getTime ();
        std::cout << "Average framerate: " << double(count)/double(now - last) << " Hz" <<  std::endl;
        count = 0;
        last = now;
    }
    std::cout<<"/------------------------------------------------------------------- "<<"END"<<" --------------------------------------------------------/"<<std::endl;
}

void bigman_optflow::pixelto3Dpoint(const sensor_msgs::PointCloud2ConstPtr &_cam_depth, const MatrixXf &pix_uv,
                                    const MatrixXf &Ppix_uv, MatrixXf &point3D)
{
    // get width and height of 2D point cloud data
    //float tc1 = ros::Time::now().toSec();
    //double now = pcl::getTime();

    unsigned int no_pix = pix_uv.rows();
    int arrayPosition1 = 0;
    int arrayPosition2 = 0;

    float X,Xdt = 0.0;
    float Y,Ydt = 0.0;
    float Z,Zdt = 0.0;
    //std::cout<<"NO of pixels: "<<no_pix<<std::endl;
    //std::cout<<"Pixel values: "<<pix_uv<<std::endl;
    // Convert from u(column/width), v(row/height) to position in array where data X,Y,Z data starts
    for(unsigned int j=0;j<no_pix;j++)
    {
        arrayPosition1 = pix_uv(j,0) + pix_uv(j,1)*640;
        arrayPosition2 = Ppix_uv(j,0) + Ppix_uv(j,1)*640;

        memcpy(&Xdt,&_cam_depth->data[arrayPosition1 * _cam_depth->point_step + _cam_depth->fields[0].offset],sizeof(float));
        memcpy(&Ydt,&_cam_depth->data[arrayPosition1 * _cam_depth->point_step + _cam_depth->fields[1].offset],sizeof(float));
        memcpy(&Zdt,&_cam_depth->data[arrayPosition1 * _cam_depth->point_step + _cam_depth->fields[2].offset],sizeof(float));

        memcpy(&X,&_cam_depth->data[arrayPosition2 * _cam_depth->point_step + _cam_depth->fields[0].offset],sizeof(float));
        memcpy(&Y,&_cam_depth->data[arrayPosition2 * _cam_depth->point_step + _cam_depth->fields[1].offset],sizeof(float));
        memcpy(&Z,&_cam_depth->data[arrayPosition2 * _cam_depth->point_step + _cam_depth->fields[2].offset],sizeof(float));

        std::cout<<"j: "<<j<<std::endl;
        std::cout<<"XYZ (dt): "<<Xdt<<" "<<Ydt<<" "<<Zdt<<std::endl;
        std::cout<<"XYZ : "<<X<<" "<<Y<<" "<<Z<<std::endl;

        point3D(j,0) = (Xdt-X)/dt;
        point3D(j,1) = (Ydt-Y)/dt;
        point3D(j,2) = (Zdt-Z)/dt;
    }
    //float tc2 = ros::Time::now().toSec();
    //double last = pcl::getTime();
    //std::cout<<"pixel to 3d point time: "<<last-now<<std::endl;

}

void bigman_optflow::msg_sync()
{
    //std::cout<<"Enters message sync !"<<std::endl;
    cam_image_ = new cam_image_sub_(n,"camera/rgb/image_rect_color",qrate);
    cam_depth_ = new cam_depth_sub_(n,"camera/depth_registered/points",qrate);
    no_cloud_sync_ = new message_filters::Synchronizer<NoCloudSyncPolicy>(NoCloudSyncPolicy(qrate),  *cam_image_, *cam_depth_);
    no_cloud_sync_->registerCallback(boost::bind(&bigman_optflow::camsync_Callback,this,_1,_2));
}
