#define _CRT_SECURE_NO_WARNINGS

#include "outlier_removal.h"
#include "measure_cpu_time.h"

void Unprojected_Points::reset() {
    n_points = n_outlier_points = 0;
    ave_of_ave_distances = std_dev_of_ave_distances = FLT_MAX;
    point_wc.clear();
    pixel_info.clear();
    ave_distance.clear();
    outlier.clear();
}

// 2024 Yehyung Kwon
// Replace objs to yuvs
// How?
int Unprojected_Points::readPointsYUV(std::vector<int>& ref_images, Config& config)
{
    FILE* fp;
    Vec3f point_wc_tmp;
    Pixel_Info pixel_info_tmp;
    
    // iter stands for frame number
    int np = 0;
    for (auto iter = ref_images.begin(); iter != ref_images.end(); iter++)
    {
        // Texture
        // 1. Read YUV values
        char filename[1024];
        sprintf(filename, "%s\\texture\\v%02d_texture_1920x1080_yuv420p.yuv", config.input_file_directory, *iter);
        std::cout << filename << std::endl;
        if ((fp = fopen(filename, "rb")) == NULL) {
            fprintf(stdout, "[read_points] No yuv file named %s exists...\n", filename);
            continue;
        }
        pixel_info_tmp.ref_cam_id = *iter;
        
        uint8_t buf[3];
        int idx = 0;
        while (fread(buf, sizeof(uint8_t), 3, fp))
        {
            // 2. Convert YUV to RGB
            int Y = buf[0];
            int U = buf[1] - 128;
            int V = buf[2] - 128;
            float R = 1.16438353f * (Y - 16.0f) + 1.83367121f * V;
            float G = 1.16438353f * (Y - 16.0f) - 0.218117282f * U - 0.545076191f * V;
            float B = 1.16438353f * (Y - 16.0f) + 2.16063023f * U;
            R = fminf(fmaxf(R, 0.0f), 255.0f);
            G = fminf(fmaxf(G, 0.0f), 255.0f);
            B = fminf(fmaxf(B, 0.0f), 255.0f);

            // 3. Write to pixel_info_tmp.color
            uint32_t row = idx / 1920;
            uint32_t col = idx % 1920;
            pixel_info_tmp.color = Vec3f(R, G, B);

            // 4. Set pixel coords & other shit
            pixel_info_tmp.pixel_coord = Vec2us(col, row);
            pixel_info.push_back(pixel_info_tmp);
            ave_distance.push_back(0.0f);
            outlier.push_back(false);
            np++;
        }
        fclose(fp);

        // Depth
        // 1. Read depth values
        sprintf(filename, "%s\\texture\\v%02d_depth_1920x1080_yuv420p16le.yuv", config.input_file_directory, *iter);
        if ((fp = fopen(filename, "rb")) == NULL) {
            fprintf(stdout, "[read_points] No yuv file named %s exists...\n", filename);
            continue;
        }
        
        uint16_t buf16[3];
        while (fread(buf16, sizeof(uint8_t), 3, fp))
        {
            // 2. Calculate
            int depth = buf16[0];
            point_wc_tmp = { depth, depth, depth }; // TODO

            // 3. Store them into point_wc
            point_wc.push_back(point_wc_tmp);
        }
        fclose(fp);
    }
    return np;
}

int Unprojected_Points::read_points(std::vector<int>& ref_images, Config& config) {
    FILE* fp;
#define LINE_BUFFER_LENGTH 1024
    char current_line[LINE_BUFFER_LENGTH];
    Vec3f point_wc_tmp;
    Pixel_Info pixel_info_tmp;

    int np = 0;
    for (auto iter = ref_images.begin(); iter != ref_images.end(); iter++) {
        char filename[1024];
        sprintf(filename, "%s\\%s\\%s%03d_in.obj", config.input_file_directory, config.frame_directory,
            config.filename_prefix, *iter); // "in" added to match current format
        if ((fp = fopen(filename, "r")) == NULL) {
            fprintf(stdout, "[read_points] No obj file named %s exists...\n", filename);
            continue;
        }
        pixel_info_tmp.ref_cam_id = *iter;
        while (fgets(current_line, LINE_BUFFER_LENGTH, fp)) {
            if (current_line[0] == 'v') {
                sscanf(current_line, "v %f %f %f %f %f %f # (%d, %d)\n",
                    &point_wc_tmp[0], &point_wc_tmp[1], &point_wc_tmp[2],
                    &pixel_info_tmp.color[0], &pixel_info_tmp.color[1], &pixel_info_tmp.color[2],
                    &pixel_info_tmp.pixel_coord[0], &pixel_info_tmp.pixel_coord[1]);
                point_wc.push_back(point_wc_tmp);
                pixel_info.push_back(pixel_info_tmp);
                ave_distance.push_back(0.0f);
                outlier.push_back(false);
                np++; 
            }
        }
        fclose(fp);
    }
    return np;
}

Command_Line_Processing_Result RGBD_Image_Filtering::read_command_line(char* next_line) {
    // NO ERROR CHECKING!
    char command[32];
    sscanf(next_line, "%s =", command);

    if (strcmp(command, "INPUT_FILE_DIRECTORY") == 0) {
        sscanf(next_line, "INPUT_FILE_DIRECTORY = %s\n", config.input_file_directory); 
        fprintf(stdout, "   - INPUT_FILE_DIRECTORY = %s\n", config.input_file_directory);
        return COMMAND_LINE_PROCESSING_DONE;
    }
    if (strcmp(command, "OUTPUT_FILE_DIRECTORY") == 0) {
        sscanf(next_line, "OUTPUT_FILE_DIRECTORY = %s\n", config.output_file_directory); 
        fprintf(stdout, "   - OUTPUT_FILE_DIRECTORY = %s\n", config.output_file_directory);
        return COMMAND_LINE_PROCESSING_DONE;
    }
    if (strcmp(command, "OUTPUT_OUTLIER_POINTS_OBJ") == 0) {
        sscanf(next_line, "OUTPUT_OUTLIER_POINTS_OBJ = %d\n", &config.output_outlier_points_obj);
        fprintf(stdout, "   - OUTPUT_OUTLIER_POINTS_OBJ = %d\n", config.output_outlier_points_obj);
        return COMMAND_LINE_PROCESSING_DONE;
    }
    if (strcmp(command, "OUTPUT_VALID_POINTS_OBJ") == 0) {
        sscanf(next_line, "OUTPUT_VALID_POINTS_OBJ = %d\n", &config.output_valid_points_obj);
        fprintf(stdout, "   - OUTPUT_VALID_POINTS_OBJ = %d\n", config.output_valid_points_obj);
        return COMMAND_LINE_PROCESSING_DONE;
    }
    if (strcmp(command, "FILENAME_PREFIX") == 0) {
        sscanf(next_line, "FILENAME_PREFIX = %s\n", config.filename_prefix); 
        fprintf(stdout, "   - FILENAME_PREFIX = %s\n", config.filename_prefix);
        return COMMAND_LINE_PROCESSING_DONE;
    }
    if (strcmp(command, "FRAMES") == 0) {
        sscanf(next_line, "FRAMES = %d %d\n", &config.frame_start, &config.n_frames); 
        fprintf(stdout, "   - FRAMES = %d %d\n", config.frame_start, config.n_frames);
        return COMMAND_LINE_PROCESSING_DONE;
    }
    if (strcmp(command, "NUMBER_OF_RUNS") == 0) {
        sscanf(next_line, "NUMBER_OF_RUNS = %d\n", &config.number_of_runs);  
        fprintf(stdout, "   - NUMBER_OF_RUNS = %d\n", config.number_of_runs);
        return COMMAND_LINE_PROCESSING_HANDLE_RUNS;
    }
    if (strcmp(command, "N_NEAREST_POINTS_TO_FIND") == 0) {
        sscanf(next_line, "N_NEAREST_POINTS_TO_FIND = %d\n", &config.n_nearest_points_to_find); 
        fprintf(stdout, "   - N_NEAREST_POINTS_TO_FIND = %d\n", config.n_nearest_points_to_find);
        return COMMAND_LINE_PROCESSING_DONE;
    }
    if (strcmp(command, "STD_DEV_INTERVAL_FACTOR") == 0) {
        sscanf(next_line, "STD_DEV_INTERVAL_FACTOR = %f\n", &config.std_dev_interval_factor); 
        fprintf(stdout, "   - STD_DEV_INTERVAL_FACTOR = %f\n", config.std_dev_interval_factor);
        return COMMAND_LINE_PROCESSING_DONE;
    }
    return COMMAND_LINE_PROCESSING_IGNORE;
}

void RGBD_Image_Filtering::read_configuration_file(const char* filename) {
    // NO ERROR CHECKING!
#define INPUT_LINE_LENGTH 256
    char next_line[INPUT_LINE_LENGTH];
    FILE* fp_cf;
    
    if ((fp_cf = fopen(filename, "r")) == NULL) {
        fprintf(stderr, "^^^ [read_configuration_file] Error: no configuration file named %s exists.\n",
            config.config_filename);
        exit(-1);
    }
    fprintf(stdout, "\n  ************************************************************\n");
    while (fgets(next_line, INPUT_LINE_LENGTH, fp_cf)) {
        Command_Line_Processing_Result result = read_command_line(next_line);
        if (result == COMMAND_LINE_PROCESSING_HANDLE_RUNS) {
            for (int i = 0; i < config.number_of_runs; i++) {
                int n_images;
                std::vector<int> images_tmp = {};
                fscanf(fp_cf, "%d", &n_images);
                for (int j = 0; j < n_images; j++) {
                    int next_image_id;
                    fscanf(fp_cf, "%d", &next_image_id);
                    images_tmp.push_back(next_image_id);
                }
                config.ref_images_in_run.push_back(images_tmp);
            }
        }
    }
    fprintf(stdout, "  ************************************************************\n\n");
    fclose(fp_cf);
}

void RGBD_Image_Filtering::build_kd_tree() {
    kd_tree.reset_kd_tree(); 
    kd_tree.set_unprojected_points(unprojected_points.point_wc, unprojected_points.n_points);
    kd_tree.build_kd_tree();
}

std::vector<int> RGBD_Image_Filtering::find_k_nearest_pixels(const Vec3f& p, int k,
    float& max_distance2) const {
    return kd_tree.find_k_nearest_pixels(p, k, max_distance2);
}

void RGBD_Image_Filtering::compute_average_distances_to_k_nearest_points() {
    for (int query_point_index = 0; query_point_index < unprojected_points.n_points; query_point_index++) {
        int n_points_counted = 0;
        float max_distance2;
        double sum_of_distances = 0.0;

        std::vector<int> nearest_points = find_k_nearest_pixels(unprojected_points.point_wc[query_point_index],
            config.n_nearest_points_to_find + 1, max_distance2);
        for (auto iter = nearest_points.begin(); iter != nearest_points.end(); iter++) {
            if (*iter == query_point_index) continue;
            double axis_distance[3];
            for (int i = 0; i < 3; i++)
                axis_distance[i]
                = unprojected_points.point_wc[*iter][i] - unprojected_points.point_wc[query_point_index][i];
            sum_of_distances += sqrt(axis_distance[0] * axis_distance[0] + axis_distance[1] * axis_distance[1]
                + axis_distance[2] * axis_distance[2]);
            n_points_counted++;
        }
        if (n_points_counted != config.n_nearest_points_to_find) { // TODO:  modify
            fprintf(stderr, "^^^ ERROR: %d != %d\n", n_points_counted, config.n_nearest_points_to_find);
            printf("qu = %d\n", query_point_index);
            for (auto iter = nearest_points.begin(); iter != nearest_points.end(); iter++) {
                printf("%d\n", *iter);
            }
        }
        unprojected_points.ave_distance[query_point_index] = sum_of_distances / n_points_counted;
    }
}

void RGBD_Image_Filtering::compute_average_and_standard_deviation_of_average_distances() {
    int n_points_counted = 0;
    double sum = 0.0, squared_sum = 0.0;
    for (int i = 0; i < unprojected_points.n_points; i++) {
        if (unprojected_points.ave_distance[i] < FLT_MAX) {
            sum += unprojected_points.ave_distance[i];
            squared_sum += unprojected_points.ave_distance[i] * unprojected_points.ave_distance[i];
            n_points_counted++;
        }
    }
    unprojected_points.ave_of_ave_distances = (float) (sum / n_points_counted);
    unprojected_points.std_dev_of_ave_distances = (float) sqrt(squared_sum / n_points_counted
        - unprojected_points.ave_of_ave_distances * unprojected_points.ave_of_ave_distances);
    fprintf(stdout, "[compute_average_and_standard_deviation_of_average_distances] ave = %f / std dev = %f\n",
        unprojected_points.ave_of_ave_distances, unprojected_points.std_dev_of_ave_distances);
}

void RGBD_Image_Filtering::determine_outlier_points() {
    int n_outlier_points = 0; 
    for (int query_point_index = 0; query_point_index < unprojected_points.n_points; query_point_index++) {
        if (unprojected_points.ave_distance[query_point_index] > unprojected_points.ave_of_ave_distances
            + config.std_dev_interval_factor * unprojected_points.std_dev_of_ave_distances) {
            unprojected_points.outlier[query_point_index] = true;
            n_outlier_points++;
        }
        else
            unprojected_points.outlier[query_point_index] = false;
    }
    unprojected_points.n_outlier_points = n_outlier_points;
    fprintf(stdout, "      [determine_outlier_points] %d outlier points found out of %d (%.2f%%) \n", n_outlier_points, 
        unprojected_points.n_points, ((float)n_outlier_points / unprojected_points.n_points) * 100.0f);
}

void RGBD_Image_Filtering::dump_outlier_points(int frame_id, std::vector<int>& ref_images) {
    char filename[256], string_tmp[256];

    sprintf(filename, "%s\\outlier_list_fr_%05d", config.output_file_directory, frame_id);
    for (auto iter = ref_images.begin(); iter != ref_images.end(); iter++) {
        sprintf(string_tmp, "_c_%03d", *iter);
        strcat(filename, string_tmp);
    }
    
    FILE* fp;
    sprintf(string_tmp, "%s.txt", filename);
    fp = fopen(string_tmp, "w");
    fprintf(fp, "%d\n", unprojected_points.n_outlier_points);
    for (int query_point_index = 0; query_point_index < unprojected_points.n_points; query_point_index++) {
        if (unprojected_points.outlier[query_point_index]) {
            fprintf(fp, "F %d C %d X %d Y %d\n", frame_id, 
                unprojected_points.pixel_info[query_point_index].ref_cam_id,
                unprojected_points.pixel_info[query_point_index].pixel_coord[0],
                unprojected_points.pixel_info[query_point_index].pixel_coord[1]);
        }
    }
    fclose(fp);

    if (config.output_outlier_points_obj) {
        sprintf(string_tmp, "%s.obj", filename);
        fp = fopen(string_tmp, "w");
        for (int query_point_index = 0; query_point_index < unprojected_points.n_points; query_point_index++) {
            if (unprojected_points.outlier[query_point_index]) {
                fprintf(fp, "v %f %f %f %f %f %f\n", unprojected_points.point_wc[query_point_index][0],
                    unprojected_points.point_wc[query_point_index][1],
                    unprojected_points.point_wc[query_point_index][2],
                    unprojected_points.pixel_info[query_point_index].color[0],
                    unprojected_points.pixel_info[query_point_index].color[1],
                    unprojected_points.pixel_info[query_point_index].color[2]);
            }
        }
        fclose(fp);
    }

    if (config.output_valid_points_obj) {
        sprintf(string_tmp, "%s_reverse.obj", filename);
        fp = fopen(string_tmp, "w");
        for (int query_point_index = 0; query_point_index < unprojected_points.n_points; query_point_index++) {
            if (!unprojected_points.outlier[query_point_index]) {
                fprintf(fp, "v %f %f %f %f %f %f\n", unprojected_points.point_wc[query_point_index][0],
                    unprojected_points.point_wc[query_point_index][1],
                    unprojected_points.point_wc[query_point_index][2],
                    unprojected_points.pixel_info[query_point_index].color[0],
                    unprojected_points.pixel_info[query_point_index].color[1],
                    unprojected_points.pixel_info[query_point_index].color[2]);
            }
        }
        fclose(fp);
    }
}

int RGBD_Image_Filtering::process_each_run(int frame_id, std::vector<int>& ref_images) {
    static __int64 _start, _freq, _end, _start_tot, _freq_tot, _end_tot;
    float time_io, time_ktb, time_adc, time_od, time_total;

    CHECK_TIME_START(_start_tot, _freq_tot);
    fprintf(stdout, "\n    [process_each_run] started to process run with reference camera [");
    for (auto iter = ref_images.begin(); iter != ref_images.end(); iter++)
        fprintf(stdout, " %d", *iter);
    fprintf(stdout, " ]\n");

    CHECK_TIME_START(_start, _freq);
    unprojected_points.reset();
#if !MODE
    unprojected_points.n_points = unprojected_points.read_points(ref_images, config);
#else
    unprojected_points.n_points = unprojected_points.readPointsYUV(ref_images, config);
#endif
    CHECK_TIME_END(_start, _end, _freq, time_io);

    CHECK_TIME_START(_start, _freq);
    build_kd_tree();
    CHECK_TIME_END(_start, _end, _freq, time_ktb);

    CHECK_TIME_START(_start, _freq);
    compute_average_distances_to_k_nearest_points();
    CHECK_TIME_END(_start, _end, _freq, time_adc);

    CHECK_TIME_START(_start, _freq);
    compute_average_and_standard_deviation_of_average_distances();
    determine_outlier_points();
    CHECK_TIME_END(_start, _end, _freq, time_od);

    float tmp_flt;
    CHECK_TIME_START(_start, _freq);
    dump_outlier_points(frame_id, ref_images);
    CHECK_TIME_END(_start, _end, _freq, tmp_flt);
    time_io += tmp_flt;
    CHECK_TIME_END(_start_tot, _end_tot, _freq_tot, time_total);

    fprintf(stdout, "    [process_each_run] finished to process run\n");
    fprintf(stdout, "                       (total time = % .2f [ktb =% .2fms/adc =% .2fms/od =% .2fms/io =% .2fms])\n",
        time_total, time_ktb, time_adc, time_od, time_io);
    return 1;
}

int RGBD_Image_Filtering::process_each_frame(int frame_id) {
    static __int64 _start, _freq, _end;
    float _compute_time;
    fprintf(stdout, "  [process_each_frame] started to process frame #%d\n", frame_id);
    CHECK_TIME_START(_start, _freq);
    sprintf(config.frame_directory, "fr_%05d", frame_id);
    for (int run_id = 0; run_id < config.number_of_runs; run_id++)
        process_each_run(frame_id, config.ref_images_in_run[run_id]);
    CHECK_TIME_END(_start, _end, _freq, _compute_time);
    fprintf(stdout, "  [process_each_frame] finished to process frame (total time =%.2fms)\n", _compute_time);
    return 1;
}

void RGBD_Image_Filtering::set_config_file(char* filename) {
    strcpy(config.config_filename, filename);
}

int RGBD_Image_Filtering::process_rgbd_image_filtering() {
    fprintf(stdout, "[process_rgbd_image_filtering] started with config file = %s\n", config.config_filename);
    read_configuration_file(config.config_filename);
    for (int frame_id = config.frame_start; frame_id < config.frame_start + config.n_frames; frame_id++) {
        process_each_frame(frame_id);
    }
    fprintf(stdout, "[process_rgbd_image_filtering] finished\n");
    return 1;
}