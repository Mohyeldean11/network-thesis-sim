
#include "./../include/opencv_perception.hpp"

 /** OPENCV LIBS **/
#include <opencv2/imgproc.hpp>

 /** CPP LIBS **/
#include <stdexcept>
#include <chrono>
#include <array>
#include <cmath>
#include <algorithm>

using namespace perception_algorithm;

// PROCESSING CONFIGURATION
namespace
{
    // MINIMUM CONTOUR AREA IN PIXELS
    // THIS VALUE WILL BE CALIBRATED USING REAL CAMERA IMAGES
    constexpr double MIN_CONTOUR_AREA = 100.0;

    // MINIMUM WIDTH AND HEIGHT OF A DETECTED CUBE FACE
    constexpr int MIN_BOUNDING_WIDTH = 8;
    constexpr int MIN_BOUNDING_HEIGHT = 8;

    // ALLOWED ASPECT RATIO RANGE
    // PERSPECTIVE CAN MAKE THE CUBE FACE APPEAR NON-SQUARE
    constexpr double MIN_ASPECT_RATIO = 0.45;
    constexpr double MAX_ASPECT_RATIO = 2.20;

    // MINIMUM RECTANGULARITY REQUIRED TO ACCEPT A CANDIDATE
    constexpr double MIN_RECTANGULARITY = 0.45;

    // HSV COLOR RANGES
    // OPENCV HUE RANGE IS 0-179, SATURATION AND VALUE ARE 0-255
    struct HSV_Range
    {
        std::string color;
        cv::Scalar lower;
        cv::Scalar upper;
    };

    const std::array<HSV_Range, 4> COLOR_RANGES =
    {{
        // RED HAS TWO HSV RANGES BECAUSE IT CROSSES THE HUE BOUNDARY
        {"RED", cv::Scalar(0, 100, 70), cv::Scalar(10, 255, 255)},

        {"YELLOW", cv::Scalar(20, 100, 80), cv::Scalar(38, 255, 255)},

        {"GREEN", cv::Scalar(39, 70, 50), cv::Scalar(90, 255, 255)},

        {"BLUE", cv::Scalar(90, 70, 50), cv::Scalar(135, 255, 255)}
    }};
}

Perception_Result OpenCV_Perception::Process_Image(const cv::Mat & input_image)
{
    // CREATING A RETURN OBJECT OF TYPE PERCEPTION_RESULT
    Perception_Result perception_result;

    // CHECKING IF THE INPUT IMAGE IS VALID
    if(input_image.empty())
    {
        throw std::invalid_argument("Invalid picture: input image is empty");
    }

    // CHECKING THE NUMBER OF IMAGE CHANNELS
    if
    (
        input_image.channels() != 1 &&
        input_image.channels() != 3 &&
        input_image.channels() != 4
    )
    {
        throw std::invalid_argument("Invalid picture: unsupported number of channels");
    }

    // START OF THE PROCESSING TIME
    auto start_time = std::chrono::steady_clock::now();

    // CONVERTING THE INPUT IMAGE TO BGR FORMAT
    // THE CURRENT PERCEPTION NODES USE CV_BRIDGE WITH BGR8
    cv::Mat bgr_image;

    if(input_image.channels() == 3)
    {
        bgr_image = input_image;
    }
    else if(input_image.channels() == 1)
    {
        cv::cvtColor(input_image, bgr_image, cv::COLOR_GRAY2BGR);
    }
    else
    {
        cv::cvtColor(input_image, bgr_image, cv::COLOR_BGRA2BGR);
    }

    // KEEPING THE ORIGINAL IMAGE RESOLUTION
    // RESIZING IS NOT REQUIRED FOR COLOR SEGMENTATION
    perception_result.image_width = bgr_image.cols;
    perception_result.image_height = bgr_image.rows;

    // CONVERTING BGR IMAGE TO HSV
    // HSV IS MORE SUITABLE FOR COLOR SEGMENTATION THAN RGB
    cv::Mat hsv_image;

    cv::cvtColor(bgr_image, hsv_image, cv::COLOR_BGR2HSV);

    // CREATING A KERNEL FOR REMOVING SMALL NOISE
    cv::Mat morphology_kernel = cv::getStructuringElement( cv::MORPH_RECT, cv::Size(3, 3));

    // PROCESSING EACH COLOR INDEPENDENTLY
    for(const auto & color_range : COLOR_RANGES)
    {
        // CREATING A MASK FOR THE CURRENT COLOR
        cv::Mat color_mask;

        cv::inRange
        (
            hsv_image,
            color_range.lower,
            color_range.upper,
            color_mask
        );

        // RED REQUIRES AN ADDITIONAL HUE RANGE
        // BECAUSE RED EXISTS AT BOTH ENDS OF THE HSV HUE SCALE
        if(color_range.color == "RED")
        {
            cv::Mat second_red_mask;

            cv::inRange
            (
                hsv_image,
                cv::Scalar(170, 100, 70),
                cv::Scalar(179, 255, 255),
                second_red_mask
            );

            cv::bitwise_or
            (
                color_mask,
                second_red_mask,
                color_mask
            );
        }

        // REMOVING SMALL NOISE FROM THE COLOR MASK
        cv::morphologyEx
        (
            color_mask,
            color_mask,
            cv::MORPH_OPEN,
            morphology_kernel
        );

        // CONNECTING SMALL GAPS INSIDE THE DETECTED COLOR REGIONS
        cv::morphologyEx
        (
            color_mask,
            color_mask,
            cv::MORPH_CLOSE,
            morphology_kernel
        );

        // COUNTING THE DETECTED COLOR PIXELS
        perception_result.colored_pixel_count += cv::countNonZero(color_mask);

        // FINDING THE CONTOURS OF THE CURRENT COLOR
        std::vector<std::vector<cv::Point>> contours;

        cv::findContours
        (
            color_mask,
            contours,
            cv::RETR_EXTERNAL,
            cv::CHAIN_APPROX_SIMPLE
        );

        // ANALYZING EACH DETECTED CONTOUR
        for(const auto & contour : contours)
        {
            // CALCULATING THE CONTOUR AREA
            double contour_area = cv::contourArea(contour);

            // REJECTING SMALL REGIONS THAT ARE MOST LIKELY NOISE
            if(contour_area < MIN_CONTOUR_AREA)
            {
                continue;
            }

            // CALCULATING THE BOUNDING RECTANGLE
            cv::Rect bounding_box = cv::boundingRect(contour);

            // CHECKING THE BOUNDING BOX DIMENSIONS
            if(bounding_box.width < MIN_BOUNDING_WIDTH || bounding_box.height < MIN_BOUNDING_HEIGHT)
            {
                continue;
            }

            // CALCULATING THE ASPECT RATIO
            double aspect_ratio = static_cast<double>(bounding_box.width) / static_cast<double>(bounding_box.height);

            // REJECTING EXTREMELY WIDE OR NARROW REGIONS
            if(aspect_ratio < MIN_ASPECT_RATIO || aspect_ratio > MAX_ASPECT_RATIO)
            {
                continue;
            }

            // CALCULATING RECTANGULARITY
            // THIS MEASURES HOW MUCH OF THE BOUNDING BOX IS OCCUPIED BY THE CONTOUR
            double bounding_box_area = static_cast<double>(bounding_box.width) * static_cast<double>(bounding_box.height);

            double rectangularity = contour_area / bounding_box_area;

            if(rectangularity < MIN_RECTANGULARITY)
            {
                continue;
            }

            // CALCULATING THE CENTER OF THE DETECTED REGION
            cv::Moments contour_moments = cv::moments(contour);

            if(contour_moments.m00 == 0.0)
            {
                continue;
            }

            double center_x = contour_moments.m10 / contour_moments.m00;
            double center_y = contour_moments.m01 / contour_moments.m00;

            // CALCULATING A HEURISTIC CONFIDENCE SCORE
            // THIS IS NOT A MACHINE-LEARNING PROBABILITY
            // IT REPRESENTS THE GEOMETRIC QUALITY OF THE DETECTED REGION
            double confidence = std::clamp(rectangularity, 0.0, 1.0);

            // CREATING A DETECTION RESULT
            Color_Detection detection;

            detection.color = color_range.color;

            detection.x = bounding_box.x;
            detection.y = bounding_box.y;
            detection.width = bounding_box.width;
            detection.height = bounding_box.height;

            detection.confidence = confidence;
            detection.contour_area = contour_area;

            detection.center_x = center_x;
            detection.center_y = center_y;

            // ADDING THE DETECTION TO THE FINAL RESULT
            perception_result.detections.push_back(detection);
        }
    }

    // COUNTING THE NUMBER OF VALID DETECTED CUBES
    perception_result.detected_cube_count = static_cast<int>(perception_result.detections.size());

    // CALCULATING THE COLORED PIXEL DENSITY
    // THIS FIELD IS RETAINED FOR COMPATIBILITY WITH THE EXISTING METRICS STRUCTURE
    double total_image_pixels = static_cast<double>(perception_result.image_width) * static_cast<double>(perception_result.image_height);

    perception_result.color_coverage = (static_cast<double>(perception_result.colored_pixel_count) / total_image_pixels) * 100.0;

    // END OF THE PROCESSING TIME
    auto end_time = std::chrono::steady_clock::now();

    // CALCULATING THE TOTAL PROCESSING DURATION
    perception_result.processing_time_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();

    // SETTING THE PROCESSING RESULT MESSAGE
    if(perception_result.detected_cube_count > 0)
    {
        perception_result.message = "Color detection completed successfully";
    }
    else
    {
        perception_result.message = "No valid colored cube detected";
    }

    return perception_result;
}
