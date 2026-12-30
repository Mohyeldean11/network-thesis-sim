#include "./../include/camera_node.hpp"




CameraNode::CameraNode(): Node("camera_node")
{
    device_id_ = this->declare_parameter<int>("device_id",0);
    image_height_ = this->declare_parameter<int>("image_height",480);
    image_width_ = this->declare_parameter<int>("image_width",640);
    capture_interval_ms_ = this->declare_parameter<int>("capture_interval_ms", 250);

    if (image_width_ <=0 || image_height_ <= 0 || capture_interval_ms_ <= 0)
    {
        throw std::invalid_argument("image_width, image_height and capture_interval_ms must be positive");
    }
    publisher_ = create_publisher<sensor_msgs::msg::Image>("/camera/image_raw",rclcpp::QoS(rclcpp::KeepLast(1)).reliable());

    // USB camera  is  exposed through Video4Linux2.
    if(!camera_.open(device_id_,cv::CAP_V4L2))
    {
        RCLCPP_ERROR
        (
            this->get_logger(),
            "Could not open USB camera device %d using V4L2. Check /dev/video%d and permissions.",
            device_id_,
            device_id_
        );
        throw std::runtime_error("Failed to open USB camera");
    }
    camera_.set(cv::CAP_PROP_FRAME_WIDTH, image_width_);
    camera_.set(cv::CAP_PROP_FRAME_HEIGHT, image_height_);
    camera_.set(cv::CAP_PROP_FPS, 1000.0 / capture_interval_ms_);
    camera_.set(cv::CAP_PROP_BUFFERSIZE, 1);

    RCLCPP_INFO
    (
        this->get_logger(),
        "USB camera opened: device=%d, requested resolution=%dx%d, capture interval=%d ms",
        device_id_,
        image_width_, 
        image_height_, 
        capture_interval_ms_
    );
    //getting info from the camera
    RCLCPP_INFO
    (
    this->get_logger(),
    "Actual camera resolution: %.0fx%.0f, FPS: %.2f",
    camera_.get(cv::CAP_PROP_FRAME_WIDTH),
    camera_.get(cv::CAP_PROP_FRAME_HEIGHT),
    camera_.get(cv::CAP_PROP_FPS)
    );

    //important call 
    //lop l 7war kolo
    timer_ = this->create_wall_timer
    (
        std::chrono::milliseconds(capture_interval_ms_)
        ,std::bind
        (
            &CameraNode::publish_image,
            this
        )
    );    
}
CameraNode::~CameraNode() 
{
    if(camera_.isOpened())
    {
        camera_.release();
    }
}
void CameraNode::publish_image()
{
    cv::Mat bgr_frame;

    if (!camera_.read(bgr_frame) || bgr_frame.empty())
    {
        RCLCPP_WARN_THROTTLE
        (
            this->get_logger(),
            *this->get_clock(),
            5000,
            "Failed to acquire an image from the USB camera"
        );

        return;
    }
    // Keep the existing 640x480 image contract. Most USB cameras support this mode directly, resize only if the device returns another size.
    if (bgr_frame.cols != image_width_ || bgr_frame.rows != image_height_)
    {
        cv::resize
        (
            bgr_frame, bgr_frame,
            cv::Size(image_width_, image_height_),
            0.0,
            0.0,
            cv::INTER_LINEAR
        );
    }

    // OpenCV captures BGR, while the existing simulated node publishes rgb8.
    // but the new perception algorithm will use bgr so its simpler to convert bgr to rgb anbd then to bgr again but we keep it
    //as all other nodes are dependent so nothing to break

    cv::Mat rgb_frame;
    cv::cvtColor(bgr_frame, rgb_frame, cv::COLOR_BGR2RGB);
    if (!rgb_frame.isContinuous())
    {
        rgb_frame = rgb_frame.clone();
    }

    //making the image ready for publishing //

    //creating a Ros image object
    sensor_msgs::msg::Image image;

    image.header.stamp = this->now();
    image.header.frame_id = "camera_link";

    image.height = static_cast<std::uint32_t>(rgb_frame.rows);
    image.width = static_cast<std::uint32_t>(rgb_frame.cols);

    image.encoding = "rgb8";
    image.is_bigendian = 0;

    image.step = static_cast<std::uint32_t>(rgb_frame.cols * rgb_frame.elemSize());
    image.data.assign(rgb_frame.data,rgb_frame.data + (static_cast<std::size_t>(image.height) * image.step));

    publisher_->publish(image);
    RCLCPP_DEBUG
    (
        this->get_logger(),
        "Published camera image: %ux%u, encoding=%s",
        image.width, image.height, image.encoding.c_str()
    );
}
