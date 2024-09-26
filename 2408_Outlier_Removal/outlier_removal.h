#pragma once

#include "kd_tree_point_cloud.h"

#define MODE 1 // 0 = Obj, 1 = YUV

struct Config {
    char config_filename[256];
    char input_file_directory[256], output_file_directory[256], frame_directory[256], filename_prefix[256];
    int n_nearest_points_to_find;
    float std_dev_interval_factor;
    int output_outlier_points_obj, output_valid_points_obj;
    int frame_start, n_frames;
    int number_of_runs;
    std::vector<std::vector<int>> ref_images_in_run;

    Config() : n_nearest_points_to_find{ 3 }, std_dev_interval_factor{ 3.0f }, output_outlier_points_obj{ 0 },
        output_valid_points_obj{ 0 }, frame_start{ -1 }, n_frames{ 0 }, number_of_runs{ 0 } {
        config_filename[0] = input_file_directory[0] = output_file_directory[0]
            = frame_directory[0] = filename_prefix[0] = '\0';
    }
};

struct Pixel_Info {
    Vec3f color;
    unsigned int ref_cam_id;
    Vec2us pixel_coord;
};

struct Unprojected_Points {
    int n_points, n_outlier_points;
    float ave_of_ave_distances, std_dev_of_ave_distances;
    std::vector<Vec3f> point_wc; // unprojected vertices
    std::vector<Pixel_Info> pixel_info; // input information
    std::vector<float> ave_distance;
    std::vector<bool> outlier;

    Unprojected_Points(): n_points{ 0 }, n_outlier_points{ 0 }, ave_of_ave_distances{ FLT_MAX },
        std_dev_of_ave_distances{ FLT_MAX }  {
    }
    void reset();
    int read_points(std::vector<int>& ref_images, Config& config);
    int readPointsYUV(std::vector<int>& ref_images, Config& config);
};

enum Command_Line_Processing_Result {
    COMMAND_LINE_PROCESSING_DONE = 0,
    COMMAND_LINE_PROCESSING_HANDLE_RUNS,
    COMMAND_LINE_PROCESSING_IGNORE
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
    void compute_average_distances_to_k_nearest_points();
    void compute_average_and_standard_deviation_of_average_distances();
    void determine_outlier_points();
    void dump_outlier_points(int frame_id, std::vector<int>& ref_images);

public:
    void set_config_file(char* filename);
    int process_rgbd_image_filtering();
};
