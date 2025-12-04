#define _CRT_SECURE_NO_WARNINGS

#include "outlier_removal.h"
#include "measure_cpu_time.h"
#include "json/json.h"

Cameras cameras[21];
float maxCurv, minCurv, maxCV, minCV;

void Unprojected_Points::reset() {
    n_points = n_outlier_points = 0;
    ave_of_ave_distances = std_dev_of_ave_distances = FLT_MAX;
    point_wc.clear();
    pixel_info.clear();
    ave_distance.clear();
    outlier.clear();
    curvature.clear();
    colorVar.clear();
    radius.clear();
}

void Unprojected_Points::readCameras(char* filename)
{
    std::ifstream jsonReader;
    jsonReader.open(filename);

    Json::Value jsonInfo;

    if (!jsonReader.is_open())
        printf("Camera file not found\n");
    else
    {
        jsonReader >> jsonInfo;

        //std::vector<vec4> ref_cam_position(REF_CAM_CNT);
        //std::vector<Matrix3x4> ref_cam_matrices(REF_CAM_CNT);

        // If the 1st camera is "viewport" ignore it and get #1~#22
        int startIdx = 0;
        if (jsonInfo["cameras"][0]["Name"].asString() == "viewport") startIdx++;

        for (int i = 0; i < 21; i++)
        {
            Json::Value cam = jsonInfo["cameras"][i + startIdx];

            cameras[i].depthRange[0] = cam["Depth_range"][0].asFloat();
            cameras[i].depthRange[1] = cam["Depth_range"][1].asFloat();
            cameras[i].focal[0] = cam["Focal"][0].asFloat();
            cameras[i].focal[1] = cam["Focal"][1].asFloat();
            cameras[i].principlePoint[0] = cam["Principle_point"][0].asFloat();
            cameras[i].principlePoint[1] = cam["Principle_point"][1].asFloat();

            glm::vec3 pos, rot;
            for (int j = 0; j < 3; j++)
            {
                pos[j] = cam["Position"][j].asFloat();
                rot[j] = cam["Rotation"][j].asFloat();
            }

            cameras[i].set_position(glm::vec3(-pos[1], pos[2], -pos[0]));
            cameras[i].set_rotation(rot);
            cameras[i].refCamMat = cameras[i].set_inverse_view_matrix();
        }
        jsonReader.close();
    }
}

// 2024 Yehyung Kwon
// Replace objs with yuvs
uint8_t buf[datSize * 3 / 2];

int Unprojected_Points::readPointsYUV(std::vector<int>& ref_images, Config& config, int frame_id)
{
    FILE* fp;
    Vec3f point_wc_tmp;
    Pixel_Info pixel_info_tmp;

    readCameras(config.camera_file);
    std::cout << "    Cameras read" << std::endl;
    
    // iter stands for camera number
    int np = 0;
    for (auto iter = ref_images.begin(); iter != ref_images.end(); iter++)
    {
        // Texture
        // 1. Read YUV values
        char filename[1024];
        sprintf(filename, "%s\\texture\\v%02d_texture_1920x1080_yuv420p.yuv", config.input_file_directory, *iter);
        std::cout << "    " << filename << std::endl;
        if ((fp = fopen(filename, "rb")) == NULL) {
            fprintf(stdout, "[read_points] No yuv file named %s exists...\n", filename);
            continue;
        }
        pixel_info_tmp.ref_cam_id = *iter;
        
        // Only read 1 frame
        fseek(fp, datSize * 3 / 2 * frame_id, SEEK_SET);
        fread(buf, sizeof(uint8_t), datSize * 3 / 2, fp);

        for (int y = 0; y < yLen; y++)
        {
            for (int x = 0; x < xLen; x++)
            {
                // Y 인덱스는 전체 해상도에서 계산
                int yIdx = y * xLen + x;

                // UV 인덱스는 2x2 블록을 처리해야 하므로 x, y 좌표를 절반으로 나누어서 계산
                int uvIdx = (y / 2) * (xLen / 2) + (x / 2);

                // U와 V의 시작 인덱스 계산
                int uIdx = datSize + uvIdx;
                int vIdx = datSize + (datSize / 4) + uvIdx; // V는 U 뒤에 위치

                // 2. Convert YUV to RGB
                int Y = buf[yIdx];
                int U = buf[uIdx] - 128;
                int V = buf[vIdx] - 128;
                //std::cout << Y << " " << U << " " << V << std::endl;
                float R = 1.16438353f * (Y - 16.0f) + 1.83367121f * V;
                float G = 1.16438353f * (Y - 16.0f) - 0.218117282f * U - 0.545076191f * V;
                float B = 1.16438353f * (Y - 16.0f) + 2.16063023f * U;
                R = fminf(fmaxf(R, 0.0f), 255.0f);
                G = fminf(fmaxf(G, 0.0f), 255.0f);
                B = fminf(fmaxf(B, 0.0f), 255.0f);

                // 3. Write to pixel_info_tmp.color
                pixel_info_tmp.color = Vec3f(R, G, B);

                // 4. Set pixel coords & other shit
                pixel_info_tmp.pixel_coord = Vec2us(x, y);
                pixel_info.push_back(pixel_info_tmp);
                ave_distance.push_back(0.0f);
                outlier.push_back(outlierType::NONE);
                np++;
            }
        }
        fclose(fp);

        // Depth
        // 1. Read depth values
        sprintf(filename, "%s\\depth\\v%02d_depth_1920x1080_yuv420p16le.yuv", config.input_file_directory, *iter);
        std::cout << "    " << filename << std::endl;
        if ((fp = fopen(filename, "rb")) == NULL) {
            fprintf(stdout, "[read_points] No yuv file named %s exists...\n", filename);
            continue;
        }

        Cameras curCam = cameras[*iter];
        TYP ndRange[2] = { 1.0 / curCam.depthRange[1], 1.0 / curCam.depthRange[0] }; // [0] = Low, [1] = High
        fseek(fp, datSize * 3 * frame_id, SEEK_SET); // Skip frames

        uint16_t buf16;
        for (int i = 0; i < datSize; i++)
        {
            fread(&buf16, sizeof(uint16_t), 1, fp);

            // 2. Calculate
            TYP normDisp = ndRange[0] + (ndRange[1] - ndRange[0]) * (static_cast<TYP>(buf16) / 65535.0);
            TYP depth = 1.0 / normDisp;

            glm::vec4 unprojVertex = {
                depth / curCam.focal[0] * ((i % 1920) + 0.5f - curCam.principlePoint[0]),
                -depth / curCam.focal[1] * ((i / 1920) + 0.5f - curCam.principlePoint[1]),
                -depth,
                1.0f
            };
            glm::vec4 worldPos = curCam.refCamMat * unprojVertex;

            // 3. Store them into point_wc
            point_wc.push_back(Vec3f(worldPos.x, worldPos.y, worldPos.z));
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
    if (strcmp(command, "CAMERA_FILE") == 0) {
        sscanf(next_line, "CAMERA_FILE = %s\n", config.camera_file);
        fprintf(stdout, "   - CAMERA_FILE = %s\n", config.camera_file);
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
    if (strcmp(command, "OUTPUT_TEXTURE_YUV") == 0) {
        sscanf(next_line, "OUTPUT_TEXTURE_YUV = %d\n", &config.output_texture_yuv);
        fprintf(stdout, "   - OUTPUT_TEXTURE_YUV = %d\n", config.output_texture_yuv);
        return COMMAND_LINE_PROCESSING_DONE;
    }
    if (strcmp(command, "OUTPUT_DEPTH_YUV") == 0) {
        sscanf(next_line, "OUTPUT_DEPTH_YUV = %d\n", &config.output_depth_yuv);
        fprintf(stdout, "   - OUTPUT_DEPTH_YUV = %d\n", config.output_depth_yuv);
        return COMMAND_LINE_PROCESSING_DONE;
    }

    // Parameters for CV, curvature & MLS
    if (strcmp(command, "CV_SEARCH_RADIUS") == 0) {
        sscanf(next_line, "CV_SEARCH_RADIUS = %f\n", &config.mlsDist);
        fprintf(stdout, "   - CV_SEARCH_RADIUS = %f\n", config.mlsDist);
        return COMMAND_LINE_PROCESSING_DONE;
    }
    if (strcmp(command, "MLS_RADIUS_MAX") == 0) {
        sscanf(next_line, "MLS_RADIUS_MAX = %f\n", &config.mlsRadMax);
        fprintf(stdout, "   - MLS_RADIUS_MAX = %f\n", config.mlsRadMax);
        return COMMAND_LINE_PROCESSING_DONE;
    }
    if (strcmp(command, "MLS_RADIUS_MIN") == 0) {
        sscanf(next_line, "MLS_RADIUS_MIN = %f\n", &config.mlsRadMin);
        fprintf(stdout, "   - MLS_RADIUS_MIN = %f\n", config.mlsRadMin);
        return COMMAND_LINE_PROCESSING_DONE;
    }
    // Changed to MAX of both values, maybe these are useless
    //if (strcmp(command, "CURVATURE_WEIGHT") == 0) {
    //    sscanf(next_line, "CURVATURE_WEIGHT = %f\n", &config.curvWeight);
    //    fprintf(stdout, "   - CURVATURE_WEIGHT = %f\n", config.curvWeight);
    //    return COMMAND_LINE_PROCESSING_DONE;
    //}
    //if (strcmp(command, "CV_WEIGHT") == 0) {
    //    sscanf(next_line, "CV_WEIGHT = %f\n", &config.varWeight);
    //    fprintf(stdout, "   - CV_WEIGHT = %f\n", config.varWeight);
    //    return COMMAND_LINE_PROCESSING_DONE;
    //}
    //// Variance so big, need to keep it level w/ curvature
    //if (strcmp(command, "CV_CURVE_RATIO") == 0) {
    //    sscanf(next_line, "CV_CURVE_RATIO = %f\n", &config.cvRatio);
    //    fprintf(stdout, "   - CV_CURVE_RATIO = %f\n", config.cvRatio);
    //    return COMMAND_LINE_PROCESSING_DONE;
    //}
    if (strcmp(command, "STD_DEV_LENIENT_VALUE") == 0) {
        sscanf(next_line, "STD_DEV_LENIENT_VALUE = %f\n", &config.std_dev_lenient_value);
        fprintf(stdout, "   - STD_DEV_LENIENT_VALUE = %f\n", config.std_dev_lenient_value);
        return COMMAND_LINE_PROCESSING_HANDLE_RUNS;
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
        // For camera designations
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

// Is this not excluding poi itself?
std::vector<int> RGBD_Image_Filtering::findNearestbyDist(const Vec3f& poi, float radius) const {
    return kd_tree.findNearestbyDist(poi, radius);
}

// Parallelization - per pixels
// Can this be applied to beyond-view calculations?
// Need to go propagation style?
void RGBD_Image_Filtering::compute_average_distances_to_k_nearest_points() {
    std::vector<std::thread> threads;
    for (int i = 0; i < THREAD_CNT; i++)
        threads.emplace_back(&RGBD_Image_Filtering::adcThreadFunc, this, i);

    for (auto& th : threads)
        th.join();
}

void RGBD_Image_Filtering::adcThreadFunc(int tIndex) {
    for (int query_point_index = tIndex; query_point_index < unprojected_points.n_points; query_point_index += THREAD_CNT) {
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
        if (n_points_counted != config.n_nearest_points_to_find) { // Not enough points, probably error in code
            fprintf(stderr, "^^^ ERROR: %d != %d\n", n_points_counted, config.n_nearest_points_to_find);
            /*printf("qu = %d\n", query_point_index);
            for (auto iter = nearest_points.begin(); iter != nearest_points.end(); iter++) {
                printf("%d\n", *iter);
            }*/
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
    fprintf(stdout, "    [compute_average_and_standard_deviation_of_average_distances] ave = %f / std dev = %f\n",
        unprojected_points.ave_of_ave_distances, unprojected_points.std_dev_of_ave_distances);
}

std::vector<int> outlierIdx;
void RGBD_Image_Filtering::determine_outlier_points() {
    int n_outlier_points_del = 0, n_outlier_points_move = 0;
    for (int query_point_index = 0; query_point_index < unprojected_points.n_points; query_point_index++) {
        if (unprojected_points.ave_distance[query_point_index] > unprojected_points.ave_of_ave_distances
            + config.std_dev_interval_factor * unprojected_points.std_dev_of_ave_distances) {
            unprojected_points.outlier[query_point_index] = outlierType::DEL;
            outlierIdx.push_back(query_point_index);
            n_outlier_points_del++;
        }
        else if (unprojected_points.ave_distance[query_point_index] > unprojected_points.ave_of_ave_distances
            + config.std_dev_lenient_value * unprojected_points.std_dev_of_ave_distances) {
            unprojected_points.outlier[query_point_index] = outlierType::MOVE;
            outlierIdx.push_back(query_point_index);
            n_outlier_points_move++;
        }
        else
            unprojected_points.outlier[query_point_index] = outlierType::NONE;
    }
    unprojected_points.n_outlier_points = n_outlier_points_del + n_outlier_points_move;
    fprintf(stdout, "    [determine_outlier_points] %d outlier points found out of %d (%.2f%%) \n",
        unprojected_points.n_outlier_points, unprojected_points.n_points,
        ((float)unprojected_points.n_outlier_points / unprojected_points.n_points) * 100.0f);
    fprintf(stdout, "    %d points to delete, %d points to move\n",
        n_outlier_points_del, n_outlier_points_move);
}

Vec3f calYUV(Vec3f rgb)
{
    float R = rgb[0], G = rgb[1], B = rgb[2];
    float Y = 0.182586f * R + 0.614231f * G + 0.0620071f * B + 16.0f;
    float U = -0.0983972f * R - 0.331015f * G + 0.429412f * B;
    float V = 0.429412f * R - 0.390037f * G - 0.0393746f * B;
    //return Vec3f(Y + 0.5f, U + 0.5f, V + 0.5f);
    return Vec3f(Y, U, V);
}

TYP calDepth(Vec3f worldPos, int camNo)
{
    glm::vec4 wc = glm::vec4(worldPos[0], worldPos[1], worldPos[2], 1.0f); // Is it 1.0f?
    Cameras curCam = cameras[camNo];
    TYP ndRange[2] = { 1.0 / curCam.depthRange[1], 1.0 / curCam.depthRange[0] };
    glm::vec4 unprojVertex = glm::inverse(curCam.refCamMat) * wc;
    TYP depth = 1.0 / -unprojVertex.z;
    depth = 65535.0 * (depth - ndRange[0]) / (ndRange[1] - ndRange[0]) + 0.5;
    return depth;
}

void RGBD_Image_Filtering::dump_outlier_points(int frame_id, std::vector<int>& ref_images) {
    char fnDepth[256], fnTex[256], filename[256], string_tmp[256];
    int camNo;
    std::string t = std::string(config.output_file_directory) + "\\texture";
    std::string d = std::string(config.output_file_directory) + "\\depth";
    std::string c = std::string(config.output_file_directory) + "\\curve";
    std::string cv = std::string(config.output_file_directory) + "\\CV";
    std::string csv = std::string(config.output_file_directory) + "\\csv";
    std::string rad = std::string(config.output_file_directory) + "\\radius";
    //std::string obj = std::string(config.output_file_directory) + "\\obj";
    char n[3];

    // Create output directory
    // Doesn't care whether the dir exist
    CreateDirectoryA(config.output_file_directory, NULL);

    sprintf(fnTex, "%s\\outlier_list", t.c_str());
    sprintf(filename, "%s\\outlier_list_fr_%05d", config.output_file_directory, frame_id);
    sprintf(fnDepth, "%s\\outlier_list", d.c_str());
    for (auto iter = ref_images.begin(); iter != ref_images.end(); iter++) {
        camNo = *iter;
        sprintf(n, "%02d", *iter);
        sprintf(string_tmp, "_c_%s", n);
        strcat(fnTex, string_tmp);
        strcat(filename, string_tmp);
        strcat(fnDepth, string_tmp);
    }
    
    if (!CreateDirectoryA(csv.c_str(), NULL) && GetLastError() != ERROR_ALREADY_EXISTS)
    {
        std::cout << "Failed to create output directory for csv files" << std::endl;
        return;
    }
    FILE* fp;
    sprintf(string_tmp, "%s\\outlier_list_%05d.csv", csv.c_str(), frame_id);
    fp = fopen(string_tmp, "w");
    fprintf(fp, "F,C,X,Y,dist,%d\n", unprojected_points.n_outlier_points);
    for (int query_point_index = 0; query_point_index < unprojected_points.n_points; query_point_index++) {
        if (unprojected_points.outlier[query_point_index] > 0) {
            fprintf(fp, "%d,%d,%d,%d,%f\n", frame_id, 
                unprojected_points.pixel_info[query_point_index].ref_cam_id,
                unprojected_points.pixel_info[query_point_index].pixel_coord[0],
                unprojected_points.pixel_info[query_point_index].pixel_coord[1],
                unprojected_points.ave_distance[query_point_index]);
        }
    }
    fclose(fp);

    // Unused
    /*if (config.output_outlier_points_obj) {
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
    }*/

    // Output everything, color-code outliers
    if (config.output_valid_points_obj) {
        sprintf(string_tmp, "%s_color_coded.obj", filename);
        fp = fopen(string_tmp, "w");
        for (int query_point_index = 0; query_point_index < unprojected_points.n_points; query_point_index++) {
            switch (unprojected_points.outlier[query_point_index])
            {
            case outlierType::NONE:
                fprintf(fp, "v %f %f %f %f %f %f\n", unprojected_points.point_wc[query_point_index][0],
                    unprojected_points.point_wc[query_point_index][1],
                    unprojected_points.point_wc[query_point_index][2],
                    unprojected_points.pixel_info[query_point_index].color[0],
                    unprojected_points.pixel_info[query_point_index].color[1],
                    unprojected_points.pixel_info[query_point_index].color[2]);
                break;
            case outlierType::MOVE: // Yellow
                fprintf(fp, "v %f %f %f %f %f %f\n", unprojected_points.point_wc[query_point_index][0],
                    unprojected_points.point_wc[query_point_index][1],
                    unprojected_points.point_wc[query_point_index][2],
                    255.0f, 255.0f, 0.0f);
                break;
            case outlierType::DEL: // Red
                fprintf(fp, "v %f %f %f %f %f %f\n", unprojected_points.point_wc[query_point_index][0],
                    unprojected_points.point_wc[query_point_index][1],
                    unprojected_points.point_wc[query_point_index][2],
                    255.0f, 0.0f, 0.0f);
                break;
            }
        }
        fclose(fp);
    }

    std::ofstream fil;
    if (config.output_texture_yuv) {
        std::cout << "    Output survivors' textures to yuv..." << std::endl;
        if (!CreateDirectoryA(t.c_str(), NULL) && GetLastError() != ERROR_ALREADY_EXISTS)
        {
            std::cout << "Failed to create output directory for textures" << std::endl;
            return;
        }

        // For textures
        sprintf(string_tmp, "%s\\v%s_texture_1920x1080_yuv420p.yuv", t.c_str(), n);
        fil.open(string_tmp, std::ios::app | std::ios::binary);

        // 1. Write all Y
        for (int y = 0; y < yLen; y++)
        {
            for (int x = 0; x < xLen; x++)
            {
                int idx = y * xLen + x;
                uint8_t Y = 0;
                // Discard only if outlier == 2 (DEL)
                if (!DISCARD_COLOR || !(unprojected_points.outlier[idx] > 1)) // Not outlier
                {
                    Vec3f yuv = calYUV(unprojected_points.pixel_info[idx].color);
                    Y = (uint8_t)yuv[0];
                }
                fil.write(reinterpret_cast<const char*>(&Y), sizeof(uint8_t));
            }
        }

        // 2. Write all U
        // For whatever reason U & V needs rounding
        for (int y = 0; y < yLen / 2; y++)
        {
            for (int x = 0; x < xLen / 2; x++)
            {
                int idx = y * 2 * xLen + x * 2;
                uint8_t U = 0;
                if (!DISCARD_COLOR || !(unprojected_points.outlier[idx] > 1)) // Not outlier
                {
                    Vec3f yuv = calYUV(unprojected_points.pixel_info[idx].color);
                    U = (uint8_t)(yuv[1] + 128.5);
                }
                fil.write(reinterpret_cast<const char*>(&U), sizeof(uint8_t));
            }
        }

        // 3. Write all V
        for (int y = 0; y < yLen / 2; y++)
        {
            for (int x = 0; x < xLen / 2; x++)
            {
                int idx = y * 2 * xLen + x * 2;
                uint8_t V = 0;
                if (!DISCARD_COLOR || !(unprojected_points.outlier[idx] > 1)) // Not outlier
                {
                    Vec3f yuv = calYUV(unprojected_points.pixel_info[idx].color);
                    V = (uint8_t)(yuv[2] + 128.5);
                }
                fil.write(reinterpret_cast<const char*>(&V), sizeof(uint8_t));
            }
        }
        fil.close();
    }

    const uint16_t tmp = 32768;

    if (config.output_depth_yuv) {
        std::cout << "    Output survivors' depths to yuv..." << std::endl;
        if (!CreateDirectoryA(d.c_str(), NULL) && GetLastError() != ERROR_ALREADY_EXISTS)
        {
            std::cout << "Failed to create output directory for depths" << std::endl;
            return;
        }

        // For depths
        // TODO: Moving point new coord issue - maybe later?
        sprintf(string_tmp, "%s\\v%s_depth_1920x1080_yuv420p16le.yuv", d.c_str(), n);
        fil.open(string_tmp, std::ios::app | std::ios::binary);

        // 1. Write all Y (depths)
        for (int y = 0; y < yLen; y++)
        {
            for (int x = 0; x < xLen; x++)
            {
                int idx = y * xLen + x;
                uint16_t Y = 0;
#if OUTLIER_REMOVAL
                if (!(unprojected_points.outlier[idx] > 1))
#endif
                {
                    TYP depth = calDepth(unprojected_points.point_wc[idx], camNo);
                    Y = (uint16_t)depth;
                }
                fil.write(reinterpret_cast<const char*>(&Y), sizeof(uint16_t));
            }
        }

        // 2. Write remaining values (all 32768)
        for (int i = 0; i < datSize / 2; i++)
            fil.write(reinterpret_cast<const char*>(&tmp), sizeof(uint16_t));
        fil.close();
    }

#if OUTPUT_WEIGHTS
    // DEBUG: Print the curvatures
    std::cout << "    Output survivors' curves to yuv..." << std::endl;
    if (!CreateDirectoryA(c.c_str(), NULL) && GetLastError() != ERROR_ALREADY_EXISTS)
    {
        std::cout << "Failed to create output directory for curve" << std::endl;
        return;
    }

    sprintf(string_tmp, "%s\\v%s_curve_1920x1080_yuv420p16le.yuv", c.c_str(), n);
    fil.open(string_tmp, std::ios::app | std::ios::binary);

    // Write Y: 32768 * normalized_curvature
    for (int y = 0; y < yLen; y++)
    {
        for (int x = 0; x < xLen; x++)
        {
            int idx = y * xLen + x;
            uint16_t Y = static_cast<uint16_t>(unprojected_points.curvature[idx] * 32768);
            fil.write(reinterpret_cast<const char*>(&Y), sizeof(uint16_t));
        }
    }

    // 2. Write remaining values (all 32768)
    for (int i = 0; i < datSize / 2; i++)
        fil.write(reinterpret_cast<const char*>(&tmp), sizeof(uint16_t));
    fil.close();

    // DEBUG: Print the CVs
    std::cout << "    Output survivors' CVs to yuv..." << std::endl;
    if (!CreateDirectoryA(cv.c_str(), NULL) && GetLastError() != ERROR_ALREADY_EXISTS)
    {
        std::cout << "Failed to create output directory for CV" << std::endl;
        return;
    }

    sprintf(string_tmp, "%s\\v%s_CV_1920x1080_yuv420p16le.yuv", cv.c_str(), n);
    fil.open(string_tmp, std::ios::app | std::ios::binary);

    // Write Y: 32768 * normalized_CV
    for (int y = 0; y < yLen; y++)
    {
        for (int x = 0; x < xLen; x++)
        {
            int idx = y * xLen + x;
            uint16_t Y = static_cast<uint16_t>(unprojected_points.colorVar[idx] * 32768);
            fil.write(reinterpret_cast<const char*>(&Y), sizeof(uint16_t));
        }
    }

    // 2. Write remaining values (all 32768)
    for (int i = 0; i < datSize / 2; i++)
        fil.write(reinterpret_cast<const char*>(&tmp), sizeof(uint16_t));
    fil.close();

    // DEBUG: Print the radii
#if !CV_CURV_TEST
    std::cout << "    Output radii to yuv..." << std::endl;
    if (!CreateDirectoryA(rad.c_str(), NULL) && GetLastError() != ERROR_ALREADY_EXISTS)
    {
        std::cout << "Failed to create output directory for radius" << std::endl;
        return;
    }

    sprintf(string_tmp, "%s\\v%s_radius_1920x1080_yuv420p16le.yuv", rad.c_str(), n);
    fil.open(string_tmp, std::ios::app | std::ios::binary);

    // Write Y: 32768 * radius(actually normScore)
    for (int y = 0; y < yLen; y++)
    {
        for (int x = 0; x < xLen; x++)
        {
            int idx = y * xLen + x;
            uint16_t Y;
            if (unprojected_points.radius[idx] < 0)
                Y = 0; // If radius is N/A - print as black
            else
                Y = static_cast<uint16_t>(unprojected_points.radius[idx] * 16384 + 16384); // At least 0.5
            fil.write(reinterpret_cast<const char*>(&Y), sizeof(uint16_t));
        }
    }

    // 2. Write remaining values (all 32768)
    for (int i = 0; i < datSize / 2; i++)
        fil.write(reinterpret_cast<const char*>(&tmp), sizeof(uint16_t));
    fil.close();
#endif

#if CV_CURV_TEST
    // For testing - CV vs curve
    sprintf(string_tmp, "%s\\v%s_CVvsCURV_1920x1080_yuv420p16le.yuv", c.c_str(), n);
    fil.open(string_tmp, std::ios::app | std::ios::binary);

    // Only curv > CV points
    for (int y = 0; y < yLen; y++)
    {
        for (int x = 0; x < xLen; x++)
        {
            int idx = y * xLen + x;
            uint16_t Y;
            if (unprojected_points.colorVar[idx] < unprojected_points.curvature[idx])
                Y = tmp;
            else
                Y = 0;
            fil.write(reinterpret_cast<const char*>(&Y), sizeof(uint16_t));
        }
    }

    // 2. Write remaining values (all 32768)
    for (int i = 0; i < datSize / 2; i++)
        fil.write(reinterpret_cast<const char*>(&tmp), sizeof(uint16_t));
    fil.close();
#endif
#endif

    // Output datas
    std::string wdName = std::string(config.output_file_directory) + "\\WeightData_" + std::to_string(frame_id) + ".csv";
    std::ofstream weightDatas(wdName, std::ios::app);
    // Datas: Cam #, Min/Max CV, Min/Max Curve
    weightDatas << n << "," << pow(10, minCV) - 1 << "," << pow(10, maxCV) - 1 << "," << minCurv * minCurv << "," << maxCurv * maxCurv << std::endl;

}

std::vector<mlsResult> resultsMLS[THREAD_CNT_MLS];
void RGBD_Image_Filtering::applyMLS()
{
    fprintf(stdout, "    [MLS] Begin\n");

    for (int i = 0; i < datSize; i++)
        unprojected_points.radius.push_back(-1); // Gonna put this here, cause why not

    // Apply log on min & max CV values
    maxCV = log10(maxCV + 1);
    minCV = log10(minCV + 1);
    fprintf(stdout, "    [MLS] log(CV): %f ~ %f\n    ", minCV, maxCV);

    // Apply log on min & max CV values
    maxCurv = sqrt(maxCurv);
    minCurv = sqrt(minCurv);
    fprintf(stdout, "    [MLS] sqrt(curve): %f ~ %f\n    ", minCurv, maxCurv);

    std::vector<std::thread> threads;
    for (int i = 0; i < THREAD_CNT_MLS; i++)
        threads.emplace_back(&RGBD_Image_Filtering::MajorLeagueSoccer, this, i);

    for (auto& th : threads)
        th.join();

    // Now apply all the calculated points
    for (const std::vector<mlsResult>& rr : resultsMLS)
    {
        for (const mlsResult mr : rr)
        {
            unprojected_points.point_wc[mr.ptIndex][0] = mr.result[0];
            unprojected_points.point_wc[mr.ptIndex][1] = mr.result[1];
            unprojected_points.point_wc[mr.ptIndex][2] = mr.result[2];
        }
    }

    // Remove all data for current frame
    for (int i = 0; i < THREAD_CNT_MLS; i++)
    {
        resultsMLS[i].clear();
    }
    fprintf(stdout, "\n    [MLS] Completed\n");
}

void RGBD_Image_Filtering::MajorLeagueSoccer(int tIndex)
{
    for (int query_point_index = tIndex; query_point_index < unprojected_points.n_points; query_point_index += THREAD_CNT_MLS)
    {
        // Only do it for outlier type 1 - MOVE
#if !CV_CURV_TEST
        if (unprojected_points.outlier[query_point_index] != 1) continue;
#endif

        // 0. Get search radius based on curvature & CV
        float normCurv = unprojected_points.curvature[query_point_index];
        float normCV = unprojected_points.colorVar[query_point_index];
        float normScore;

        // Apply log transform for CV - address outlier (too large)
        normCV = log10(normCV + 1);

        // Apply sqrt for curv - address outlier (too large)
        normCurv = sqrt(normCurv);

        // If curvature is NaN, just apply CV only
        if (!isnan(normCurv))
        {
            normCurv = (normCurv - minCurv) / (maxCurv - minCurv);
            normCV = (normCV - minCV) / (maxCV - minCV);
            normScore = std::max(normCurv, normCV);
            //normScore = (normCV - minCV) / (maxCV - minCV); // Disable Curvature for now
        }
        else
            normScore = (normCV - minCV) / (maxCV - minCV);

        // DEBUG: Set weights to normalized version
        unprojected_points.curvature[query_point_index] = isnan(normCurv) ? 0.0f : normCurv;
        unprojected_points.colorVar[query_point_index] = normCV;
#if CV_CURV_TEST
        continue; // FOR CV & CURVATURE TESTING
#endif

        // Fast increase if closer to 0, slow increase otherwise
        // Linear: just use normScore
        // Root: f(x) = c^(1/k)
        //normScore = pow(normScore, 1.0 / 2.0);
        // Map it in reverse
        float searchRad = config.mlsRadMax - normScore * (config.mlsRadMax - config.mlsRadMin);
        unprojected_points.radius[query_point_index] = normScore;

        // 1. Find neighbors from set distance
        Vec3f poi = unprojected_points.point_wc[query_point_index];
        std::vector<int> neighbors = findNearestbyDist(poi, searchRad * searchRad);
        
        // What is going on here
        // 2. Calculate weights for neighbors
        std::vector<float> weights;
        int nSize = neighbors.size();

        for (int xx = 0; xx < nSize; xx++)
        {
            int nn = neighbors[xx];
            if (nn == query_point_index)
            {
                neighbors.erase(neighbors.begin() + xx);
                continue; // Exclude its own point
            }
            float dist = squared_distance(poi, unprojected_points.point_wc[nn]);
            float weight = -dist / (searchRad * searchRad);
            weight = exp(weight);
            weights.push_back(weight);
            //std::cout << "|" << weight << "|";
        }

        // 3. Local plane fitting w/ weight
        // a. Weighted center of mass
        nSize = neighbors.size();
        Vec3f sum = Vec3f(0, 0, 0);
        float wSum = 0;
        
        if (nSize == 0)
        {
            Eigen::Vector3f thisPt(poi[0], poi[1], poi[2]);
            mlsResult res = { query_point_index, thisPt };
            resultsMLS[tIndex].push_back(res);
            //unprojected_points.outlier[query_point_index] = true; // No processing
            continue;
        }

        for (int i = 0; i < nSize; i++)
        {
            sum += weights[i] * unprojected_points.point_wc[neighbors[i]];
            wSum += weights[i];
        }
        Eigen::Vector3f wCentr(sum[0] / wSum, sum[1] / wSum, sum[2] / wSum);

        // b. Covariance Matrix
        Eigen::Matrix3f covMat = Eigen::Matrix3f::Zero();
        for (int i = 0; i < nSize; i++)
        {
            Vec3f vn = unprojected_points.point_wc[neighbors[i]];
            Eigen::Vector3f cn(vn[0], vn[1], vn[2]);
            cn -= wCentr; // cn = Diff from centroid
            covMat += weights[i] * cn * cn.transpose();
        }

        // c. Eigendecomposition & normal vec
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eigenSolver(covMat);
        if (eigenSolver.info() != Eigen::Success)
        {
            std::cerr << "Eigendecomposition Failed!" << std::endl
                << "neighbor: " << neighbors.size() << std::endl
                << "covMat: " << covMat << std::endl
                << "wSum: " << wSum << std::endl;
                //<< "weights: " << weights << std::endl;
            return;
        }
        Eigen::Vector3f normVec = eigenSolver.eigenvectors().col(0); // Normal = 1st eigenVec

        // 4. Projection
        // Plane: (wCentr, normVec)
        Eigen::Vector3f poiEigen(poi[0], poi[1], poi[2]);
        Eigen::Vector3f cen2Poi = poiEigen - wCentr;
        float dist2Plane = cen2Poi.dot(normVec);
        Eigen::Vector3f projection = poiEigen - dist2Plane * normVec;

        // Got the new point, now how do I turn this into depth?
        // nvm just put it into unprojected_points.point_wc[query_point_index]
        // Not actually apply the values just yet, do it after all run is finished
        mlsResult res = { query_point_index, projection };
        resultsMLS[tIndex].push_back(res);
    }

    fprintf(stdout, "#%d ", tIndex);
}

// Use OpenCV to get CIELAB image of the frame
void RGBD_Image_Filtering::calCielab()
{
    // Load the frame to opencv Mat
    cv::Mat bgr(1080, 1920, CV_8UC3);
    for (int i = 0; i < 1080; i++)
    {
        for (int j = 0; j < 1920; j++)
        {
            cv::Vec3b& pixel = bgr.at<cv::Vec3b>(i, j);
            pixel[0] = unprojected_points.pixel_info[i * 1920 + j].color[2];
            pixel[1] = unprojected_points.pixel_info[i * 1920 + j].color[1];
            pixel[2] = unprojected_points.pixel_info[i * 1920 + j].color[0];
        }
    }

    // Convert to CIELAB
    cv::cvtColor(bgr, unprojected_points.cielab, cv::COLOR_BGR2Lab);
    //cv::imshow("Image", unprojected_points.cielab);
    //cv::waitKey(0);
}

void RGBD_Image_Filtering::CVThreads(int tIndex)
{
    // Maybe change its name?
    float searchRad = config.mlsDist;

    for (int query_point_index = tIndex; query_point_index < unprojected_points.n_points; query_point_index += THREAD_CNT_MLS)
    {
        // 1. Get nearest points using kd-tree
        // Reuse the mechanic from MLS
        Vec3f poi = unprojected_points.point_wc[query_point_index];
#if !CV_CURV_TEST
        if (unprojected_points.outlier[query_point_index] != 1) continue;
#endif

        // NOTE: This only finds non-DEL (index 0 & 1)
        std::vector<int> neighbors = findNearestbyDist(poi, searchRad * searchRad);

        // 2. Calculate the points' variance of color
        // Save it in unprojected_points
        // Calculate color average & centroid

        // WHAT IF NSIZE IS 0?
        // Why is there no neighbors?
        cv::Vec3f avg(0, 0, 0);
        Vec3f centroid(0, 0, 0);
        int nSize = neighbors.size();
        for (int nn : neighbors)
        {
            int row = nn / 1920;
            int col = nn % 1920;

            cv::Vec3i pixel = unprojected_points.cielab.at<cv::Vec3b>(row, col);
            avg += pixel;
            centroid += unprojected_points.point_wc[nn];
        }
        avg /= nSize;
        centroid /= nSize;

        // Calculate variance
        float variance = 0.0f;
        for (int nn : neighbors)
        {
            int row = nn / 1920;
            int col = nn % 1920;

            cv::Vec3f pixel = unprojected_points.cielab.at<cv::Vec3b>(row, col);
            cv::Vec3f diff = pixel - avg;
            variance += diff.dot(diff);
        }
        variance /= nSize;

        // 3. Calculate the curvature from neighboring points
        // Covariance Matrix
        Eigen::Matrix3f covMat = Eigen::Matrix3f::Zero();
        Eigen::Vector3f wCentr(centroid[0], centroid[1], centroid[2]);
        for (int i = 0; i < nSize; i++)
        {
            Vec3f vn = unprojected_points.point_wc[neighbors[i]];
            Eigen::Vector3f cn(vn[0], vn[1], vn[2]);
            cn -= wCentr; // cn = Diff from centroid
            covMat += cn * cn.transpose();
        }

        // Eigendecomposition
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eigenSolver(covMat);
        if (eigenSolver.info() != Eigen::Success)
        {
            std::cerr << "Eigendecomposition Failed!" << std::endl;
            return;
        }

        // Calculate curvature w/ eigenvalues
        // For some points THERE IS NO NEIGHBOR
        Eigen::Vector3f curvVec = eigenSolver.eigenvalues();
        float curv = curvVec[0] / (curvVec.sum());
        
        // Fallback
        if (curv < 0.00001f) curv = 0.0f;
        if (isnan(variance))
            variance = 0; // What?


        // 4. Save curvature & CV
        // NaN checking will be done while calculating score
        unprojected_points.curvature[query_point_index] = curv;
        unprojected_points.colorVar[query_point_index] = variance;

        // NaNs are always unordered, so no worries
        if (curv > maxCurv) maxCurv = curv;
        if (curv < minCurv) minCurv = curv;
        if (variance > maxCV) maxCV = variance;
        if (variance < minCV) minCV = variance;
    }

    fprintf(stdout, "#%d ", tIndex);
}

void RGBD_Image_Filtering::calRadiusWeights()
{
    kd_tree.setOutlier(unprojected_points.outlier);

    // Init score vector
    for (int i = 0; i < datSize; i++)
    {
        unprojected_points.curvature.push_back(0);
        unprojected_points.colorVar.push_back(0);
    }
    maxCurv = -114514; minCurv = 114514; maxCV = -114514; minCV = 114514;

    fprintf(stdout, "    [Color variance & curvature] Begin\n    ");
    std::vector<std::thread> threads;
    for (int i = 0; i < THREAD_CNT_MLS; i++)
        threads.emplace_back(&RGBD_Image_Filtering::CVThreads, this, i);

    for (auto& th : threads)
        th.join();
    fprintf(stdout, "\n    [Color variance & curvature] Completed\n");
    fprintf(stdout, "    [Color variance & curvature] CV: %f ~ %f, Curv: %f ~ %f\n",
        minCV, maxCV, minCurv, maxCurv);
}

int RGBD_Image_Filtering::process_each_run(int frame_id, std::vector<int>& ref_images) {
    static __int64 _start, _freq, _end, _start_tot, _freq_tot, _end_tot;
    float time_io, time_ktb, time_mls, time_weights, time_cielab, time_total, time_adc, time_od;

    CHECK_TIME_START(_start_tot, _freq_tot);
    fprintf(stdout, "\n    [process_each_run] started to process run with reference camera [");
    for (auto iter = ref_images.begin(); iter != ref_images.end(); iter++)
        fprintf(stdout, " %d", *iter);
    fprintf(stdout, " ]\n");

    CHECK_TIME_START(_start, _freq);
    unprojected_points.reset();
    //unprojected_points.n_points = unprojected_points.read_points(ref_images, config); // For obj
    unprojected_points.n_points = unprojected_points.readPointsYUV(ref_images, config, frame_id); // For YUV
    CHECK_TIME_END(_start, _end, _freq, time_io);

    CHECK_TIME_START(_start, _freq);
    build_kd_tree();
    CHECK_TIME_END(_start, _end, _freq, time_ktb);

    // Get CIELAB image of the frame
    CHECK_TIME_START(_start, _freq);
    calCielab();
    CHECK_TIME_END(_start, _end, _freq, time_cielab);
    
    // For when we need some outlier removal
    CHECK_TIME_START(_start, _freq);
#if OUTLIER_REMOVAL
    compute_average_distances_to_k_nearest_points();
#endif
    CHECK_TIME_END(_start, _end, _freq, time_adc);

    CHECK_TIME_START(_start, _freq);
#if OUTLIER_REMOVAL
    compute_average_and_standard_deviation_of_average_distances();
    determine_outlier_points();
#endif
    CHECK_TIME_END(_start, _end, _freq, time_od);
    
    // Calculate scores for all pixels
    // Must be done after outlier removal
    // Except outliers
    CHECK_TIME_START(_start, _freq);
#if DO_MLS
    calRadiusWeights();
#endif
    CHECK_TIME_END(_start, _end, _freq, time_weights);

    // Apply MLS for outliers type 1 - MOVE
    CHECK_TIME_START(_start, _freq);
#if DO_MLS
    applyMLS();
#endif
    CHECK_TIME_END(_start, _end, _freq, time_mls);

    float tmp_flt;
    CHECK_TIME_START(_start, _freq);
    dump_outlier_points(frame_id, ref_images);
    CHECK_TIME_END(_start, _end, _freq, tmp_flt);
    time_io += tmp_flt;
    CHECK_TIME_END(_start_tot, _end_tot, _freq_tot, time_total);

    fprintf(stdout, "    [process_each_run] finished to process run\n");
    fprintf(stdout, "                       (total time = % .2f [ktb =% .2fms/lab =% .2fms/wts =% .2fms/mls =% .2fms/io =% .2fms])\n",
        time_total, time_ktb, time_cielab, time_weights, time_mls, time_io);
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
    
    float timeSec = _compute_time / 1000.0f;
    int timeMin = (int)timeSec / 60;
    fprintf(stdout, "  [process_each_frame] finished to process frame (total time = %dmin %.5fsec)\n"
        , timeMin,  timeSec - timeMin * 60.0);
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

    // Auto-copy AtlasGen to output folder
    // Auto run not working FUCK
    std::string cmd = "copy C:\\Users\\grpicasso\\Documents\\MIV\\MasterThesis\\mlsOutput\\AtlasGen.bat " + (std::string)config.output_file_directory;
    system(cmd.c_str());

    // Output params to folder
    std::ofstream params(std::string(config.output_file_directory) + "\\params.txt", std::ios::app);
    params << "PtsToFind: " << config.n_nearest_points_to_find << "\nThreshold #1: " << config.std_dev_interval_factor << "\nThreshold #2: " << config.std_dev_lenient_value
        << "\nCVSearchRad: " << config.mlsDist << "\nMaxMLSRad: " << config.mlsRadMax << "\nMinMLSRad: " << config.mlsRadMin << std::endl;
    params.close();
    return 1;
}