
#ifndef PERCEPTION_ALGORITHM_LOCAL_HPP_
#define PERCEPTION_ALGORITHM_LOCAL_HPP_

/* A GENERIC CLASS ABSTRACT TO BE INHERITED FROM :
                                                        A. CLASSIC OPENCV
                                                        B. YOLO OPENCV
*/

 /** CPP LIBS **/
#include <string>
#include <vector>

 /** OPENCV LIBS **/
#include <opencv2/core.hpp>

namespace perception_algorithm
{
    // INFORMATION ABOUT EACH DETECTED COLORED CUBE
    struct Color_Detection
    {
        std::string color{};

        // BOUNDING BOX COORDINATES IN THE ORIGINAL IMAGE
        int x{0};
        int y{0};
        int width{0};
        int height{0};

        // DETECTION MEASUREMENTS
        double confidence{0.0};
        double contour_area{0.0};
        double center_x{0.0};
        double center_y{0.0};
    };

    // OUTPUT FROM THE PERCEPTION MODEL
    struct Perception_Result
    {
        int image_width{0};
        int image_height{0};

        // PRESERVING THE EXISTING METRICS FIELDS
        int colored_pixel_count{0};
        double processing_time_ms{0.0};
        std::string message{};
        double color_coverage{0.0};

        // NEW COLOR DETECTION RESULTS
        std::vector<Color_Detection> detections{};
        int detected_cube_count{0};
    };

    // PERCEPTION ALGORITHM CLASS
    class Perception_Algorithm
    {
    public:

        virtual ~Perception_Algorithm() = default;

        virtual Perception_Result Process_Image(const cv::Mat & input_image) = 0;
    };
}

#endif
