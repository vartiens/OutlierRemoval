#pragma once
#define _SILENCE_ALL_CXX17_DEPRECATION_WARNINGS

#include "kd_tree_point_cloud.h"
#include<fstream>
#include<thread>
#include<Windows.h>
#include "glm/glm.hpp"
#include "Eigen/Eigenvalues"
#include "Eigen/Dense"
#include<opencv2/opencv.hpp>

// If true, delete outlier colors
// Retain original colors otherwise
#define DISCARD_COLOR false
#define THREAD_CNT 32
#define THREAD_CNT_MLS 64
#define TYP double // For testing
#define OUTLIER_REMOVAL true // Only if removal is needed
#define OUTPUT_WEIGHTS true // When CV & curve yuv files are needed
#define DO_MLS true // False to do outlier removal only
#define CV_CURV_TEST false
//#define CURV_CUT_THRESHOLD 1.0

struct Config {
    char config_filename[256];
    char input_file_directory[256], output_file_directory[256], frame_directory[256];//, filename_prefix[256];
    char camera_file[256];
    int n_nearest_points_to_find;
    float std_dev_interval_factor, std_dev_lenient_value;

    // CV, curv & MLS parameters
    float mlsDist, mlsRadMax, mlsRadMin, curvWeight, varWeight, cvRatio;

    int output_outlier_points_obj, output_valid_points_obj;
    int output_texture_yuv, output_depth_yuv;
    int frame_start, n_frames;
    int number_of_runs;
    std::vector<std::vector<int>> ref_images_in_run;

    Config() : n_nearest_points_to_find{ 3 }, std_dev_interval_factor{ 3.0f }, std_dev_lenient_value{ 4.0f }, output_outlier_points_obj{ 0 },
        mlsDist { 1.0f }, mlsRadMax{ 1.0f }, mlsRadMin{ 1.0f }, curvWeight{ 1.0f }, varWeight{ 1.0f }, cvRatio{ 1.0f },
        output_valid_points_obj{ 0 }, output_texture_yuv{ 0 }, output_depth_yuv{ 0 }, frame_start{ -1 },
        n_frames{ 0 }, number_of_runs{ 0 } {
        config_filename[0] = input_file_directory[0] = output_file_directory[0]
            = frame_directory[0] = camera_file[0] = '\0';// = filename_prefix[0] = '\0';
    }
};

struct Pixel_Info {
    Vec3f color;
    unsigned int ref_cam_id;
    Vec2us pixel_coord;
};

struct Cameras {
    float focal[2];
    float principlePoint[2];
    float depthRange[2];
    glm::vec3 position = glm::vec3(0);
    glm::vec3 rotation = glm::vec3(0); // yaw, pitch, raw
    glm::vec3 u = { 1, 0, 0 };
    glm::vec3 v = { 0, 1, 0 };
    glm::vec3 n = { 0, 0, 1 };
    glm::mat4 refCamMat;

    void set_position(glm::vec3 p) {
        position[0] = -p[1];
        position[1] = p[2];
        position[2] = -p[0];
    }

    void set_rotation(glm::vec3 r) {
        constexpr float deg_2_rad = 3.1415927f / 180.f;

        r[0] = deg_2_rad * -r[0];
        r[1] = deg_2_rad * r[1];
        r[2] = deg_2_rad * r[2];

        if (abs(r[0]) > 0.0001) rotation[0] -= r[0];
        if (abs(r[1]) > 0.0001) rotation[1] -= r[1];
        if (abs(r[2]) > 0.0001) rotation[2] -= r[2];

        if (abs(rotation[0]) > 0.0001)
            rotateAxis(rotation[0], &v, &n, &u);
        if (abs(rotation[1]) > 0.0001)
            rotateAxis(rotation[1], &u, &v, &n);
        if (abs(rotation[2]) > 0.0001)
            rotateAxis(rotation[2], &n, &u, &v);

        rotation = glm::vec3(0);
    }

    void rotateAxis(float rad_angle, glm::vec3* u, glm::vec3* v, glm::vec3* n) {  // rotate u, v->n
        float sina, cosa;
        glm::vec3 tempAxis;

        sina = sin(rad_angle);
        cosa = cos(rad_angle);

        // calculate v vector
        tempAxis = *v * cosa + cross(*u, *v) * sina;
        *v = tempAxis;
        normalize(v);

        // calculate u vector
        tempAxis = cross(*u, *v);

        *n = tempAxis;
        normalize(n);
    }

    glm::mat4 set_inverse_view_matrix()
    {
        glm::mat4 reference_camera_inverse_view_matrix = {
            u.x, v.x, n.x, position.x,
            u.y, v.y, n.y, position.y,
            u.z, v.z, n.z, position.z,
            0.0f, 0.0f, 0.0f, 1.0f };

        return reference_camera_inverse_view_matrix;
    }

    void normalize(glm::vec3* vec)
    {
        double sum = (*vec)[0] * (*vec)[0] + (*vec)[1] * (*vec)[1] + (*vec)[2] * (*vec)[2];
        sum = sqrt(sum);
        *vec /= sum;
    }
};

constexpr int datSize = 1920 * 1080;
constexpr int xLen = 1920;
constexpr int yLen = 1080;

struct Unprojected_Points {
    int n_points, n_outlier_points;
    float ave_of_ave_distances, std_dev_of_ave_distances;
    std::vector<Vec3f> point_wc; // unprojected vertices
    std::vector<Pixel_Info> pixel_info; // input information
    std::vector<float> radius; // For checking MLS radius
    //std::vector<float> colorVariance;
    //std::vector<float> curvature;
    std::vector<float> curvature, colorVar;
    std::vector<float> ave_distance;
    std::vector<outlierType> outlier;
    cv::Mat cielab; // For saving CIELAB image

    Unprojected_Points(): n_points{ 0 }, n_outlier_points{ 0 }, ave_of_ave_distances{ FLT_MAX },
        std_dev_of_ave_distances{ FLT_MAX }  {
    }
    void reset();
    //int read_points(std::vector<int>& ref_images, Config& config);
    int readPointsYUV(std::vector<int>& ref_images, Config& config, int frame_id);
    void readCameras(char*);
};

enum Command_Line_Processing_Result {
    COMMAND_LINE_PROCESSING_DONE = 0,
    COMMAND_LINE_PROCESSING_HANDLE_RUNS,
    COMMAND_LINE_PROCESSING_IGNORE
};

struct mlsResult
{
    int ptIndex;
    Eigen::Vector3f result;
};

class RGBD_Image_Filtering {
private:
    Config config;
    Unprojected_Points unprojected_points;
    Kd_Tree kd_tree;

    Command_Line_Processing_Result read_command_line(char* next_line);
    void read_configuration_file(const char* filename);

    int process_each_run(int frame_id, std::vector<int>& ref_images);
    int process_each_frame(int frame_id);

    void build_kd_tree();
    std::vector<int> find_k_nearest_pixels(const Vec3f& p, int k,
        float& max_distance2) const;
    std::vector<int> findNearestbyDist(const Vec3f& poi, float radius) const;
    void compute_average_distances_to_k_nearest_points();
    void adcThreadFunc(int); // For using threads
    void compute_average_and_standard_deviation_of_average_distances();
    void determine_outlier_points();
    void applyMLS();
    void calRadiusWeights();
    void calCielab();
    void CVThreads(int); // Calculate color variance for all points
    void MajorLeagueSoccer(int); // Apply MLS for all points
    void dump_outlier_points(int frame_id, std::vector<int>& ref_images);

    Eigen::Matrix3f xyzMat;/* = {{0.4124564, 0.3575761, 0.1804375},
        {0.2126729, 0.7151522, 0.0721750},
        {0.0193339, 0.1191920, 0.9503041} };*/

public:
    void set_config_file(char* filename);
    int process_rgbd_image_filtering();
};
