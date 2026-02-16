#ifndef POINT_CLOUD_GENERATION_CU
#define POINT_CLOUD_GENERATION_CU

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/string.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <point_cloud_cuda_msgs/srv/depth2_point_cloud.hpp>
#include <cv_bridge/cv_bridge_export.h>
#include <cv_bridge/rgb_colors.hpp>
#include <memory>
#include <cuda_runtime.h>

#ifdef __cplusplus
extern "C"
{
#endif

    void launch_depth_to_pointcloud(
        const float *d_depth,
        int width,
        int height,
        float fx, float fy,
        float cx, float cy,
        float3 *d_points);

#ifdef __cplusplus
}
#endif

class PointCloudGeneratorCuda : public rclcpp::Node
{
public:
    using Depth2PointCloud = point_cloud_cuda_msgs::srv::Depth2PointCloud;

    PointCloudGeneratorCuda() : Node("plc_cuda")
    {
        debug_pub_ =
            this->create_publisher<std_msgs::msg::String>("plc_cuda/debug", 10);

        service_ = this->create_service<Depth2PointCloud>(
            "depth_to_pointcloud",
            std::bind(&PointCloudGeneratorCuda::point_cloud_generation, this,
                      std::placeholders::_1, std::placeholders::_2));

        RCLCPP_INFO(this->get_logger(), "CUDA point cloud service ready.");
    }

private:
    void point_cloud_generation(
        const std::shared_ptr<Depth2PointCloud::Request> request,
        std::shared_ptr<Depth2PointCloud::Response> response)
    {
        RCLCPP_INFO(this->get_logger(), "Received request.");

        // Convert ROS Image → OpenCV
        cv_bridge::CvImageConstPtr cv_ptr;

        if (request->depth.encoding == sensor_msgs::image_encodings::TYPE_16UC1)
        {
            cv_ptr = cv_bridge::toCvShare(std::make_shared<sensor_msgs::msg::Image>(request->depth),
                                          sensor_msgs::image_encodings::TYPE_16UC1);
        }
        else if (request->depth.encoding ==
                 sensor_msgs::image_encodings::TYPE_32FC1)
        {
            cv_ptr = cv_bridge::toCvShare(std::make_shared<sensor_msgs::msg::Image>(request->depth),
                                          sensor_msgs::image_encodings::TYPE_32FC1);
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "Unsupported depth encoding.");
            return;
        }

        const int width = request->width;
        const int height = request->height;
        const size_t N = width * height;

        // Convert to float depth buffer (meters)
        std::vector<float> depth_float(N);

        if (cv_ptr->image.type() == CV_16UC1)
        {
            const uint16_t *depth_raw =
                reinterpret_cast<uint16_t *>(cv_ptr->image.data);

            for (size_t i = 0; i < N; ++i)
                depth_float[i] = depth_raw[i] * 0.001f; // mm → meters
        }
        else if (cv_ptr->image.type() == CV_32FC1)
        {
            memcpy(depth_float.data(), cv_ptr->image.data, N * sizeof(float));
        }

        // GPU memory
        float *d_depth = nullptr;
        float3 *d_points = nullptr;

        cudaMalloc(&d_depth, N * sizeof(float));
        cudaMalloc(&d_points, N * sizeof(float3));

        cudaMemcpy(d_depth, depth_float.data(), N * sizeof(float),
                   cudaMemcpyHostToDevice);

        launch_depth_to_pointcloud(d_depth, width, height, request->fx, request->fy,
                                   request->cx, request->cy, d_points);

        cudaDeviceSynchronize();

        std::vector<float3> h_points(N);

        cudaMemcpy(h_points.data(), d_points, N * sizeof(float3),
                   cudaMemcpyDeviceToHost);

        cudaFree(d_depth);
        cudaFree(d_points);

        // Build PointCloud2
        sensor_msgs::msg::PointCloud2 cloud;

        cloud.header = request->depth.header;
        cloud.height = height;
        cloud.width = width;
        cloud.is_dense = false;
        cloud.is_bigendian = false;

        cloud.fields.resize(3);

        cloud.fields[0].name = "x";
        cloud.fields[0].offset = 0;
        cloud.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
        cloud.fields[0].count = 1;

        cloud.fields[1].name = "y";
        cloud.fields[1].offset = 4;
        cloud.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
        cloud.fields[1].count = 1;

        cloud.fields[2].name = "z";
        cloud.fields[2].offset = 8;
        cloud.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
        cloud.fields[2].count = 1;

        cloud.point_step = 12; // 3 floats
        cloud.row_step = cloud.point_step * width;
        cloud.data.resize(N * cloud.point_step);

        memcpy(cloud.data.data(), h_points.data(), N * sizeof(float3));

        response->point_cloud = cloud;

        std_msgs::msg::String dbg;
        dbg.data = "GPU cloud generated: " + std::to_string(width) + "x" +
                   std::to_string(height);
        debug_pub_->publish(dbg);

        RCLCPP_INFO(this->get_logger(), "Response sent.");
    }

    rclcpp::Service<Depth2PointCloud>::SharedPtr service_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr debug_pub_;
};

#endif