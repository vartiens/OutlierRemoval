#define _CRT_SECURE_NO_WARNINGS

#include "outlier_removal.h"
#include "measure_cpu_time.h"
#include "json/json.h"
using MaxHeap = std::priority_queue<std::pair<float, int>>;

Cameras cameras[21];

void Unprojected_Points::reset() {
    n_points = n_outlier_points = 0;
    ave_of_ave_distances = std_dev_of_ave_distances = FLT_MAX;
    point_wc.clear();
    pixel_info.clear();
    ave_distance.clear();
    outlier.clear();
}

void Unprojected_Points::readCameras()
{
    std::ifstream jsonReader;
    jsonReader.open("Cameras.json");

    Json::Value jsonInfo;

    if (!jsonReader.is_open())
        printf("Cameras.json not found\n");
    else
    {
        jsonReader >> jsonInfo;

        //std::vector<vec4> ref_cam_position(REF_CAM_CNT);
        //std::vector<Matrix3x4> ref_cam_matrices(REF_CAM_CNT);

        for (int i = 0; i < 21; i++)
        {
            Json::Value cam = jsonInfo["cameras"][i + 1];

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
        printf("Cameras.json found - cameras read\n");
    }
}

// 2024 Yehyung Kwon
// Replace objs to yuvs
uint8_t buf[datSize * 3 / 2];

int Unprojected_Points::readPointsYUV(std::vector<int>& ref_images, Config& config, int frame_id)
{
    FILE* fp;
    Vec3f point_wc_tmp;
    Pixel_Info pixel_info_tmp;

    readCameras();
    
    // iter stands for camera number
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
                outlier.push_back(false);
                np++;
            }
        }
        fclose(fp);

        // Depth
        // 1. Read depth values
        sprintf(filename, "%s\\depth\\v%02d_depth_1920x1080_yuv420p16le.yuv", config.input_file_directory, *iter);
        std::cout << std::endl << filename << std::endl;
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

/*int Unprojected_Points::read_points(std::vector<int>& ref_images, Config& config) {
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
}*/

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
    /*if (strcmp(command, "FILENAME_PREFIX") == 0) {
        sscanf(next_line, "FILENAME_PREFIX = %s\n", config.filename_prefix); 
        fprintf(stdout, "   - FILENAME_PREFIX = %s\n", config.filename_prefix);
        return COMMAND_LINE_PROCESSING_DONE;
    }*/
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

// Need to delete this
std::vector<int> RGBD_Image_Filtering::find_k_nearest_pixels(const Vec3f& p, int k,
    float& max_distance2) const {
    return kd_tree.find_k_nearest_pixels(p, k, max_distance2);
}

// These two would have to go
// Somehow DP is not working
__global__ void pop(gpuMaxHeap* mh/*, _mhElement* ret*/) // Returns through *ret, seems like not used
{
    //*ret = mh->datas[0];
    mh->botIdx--;
    for (int i = 0; i < mh->botIdx; i++)
        mh->datas[i] = mh->datas[i + 1];
}

__global__ void emplace(gpuMaxHeap* mh, float f, int i) // Must make this into non-member function
{
    _mhElement x{ f, i };
    int tmpIdx = mh->botIdx - 1;
    mh->datas[mh->botIdx++] = x;
    _mhElement tmp{};
    while (tmpIdx >= 0 && x.first >= mh->datas[tmpIdx].first) { SWAP(x, mh->datas[tmpIdx], tmp) tmpIdx--; }
}

// Where does kd_tree_nodes come from?
__global__ void findNearestKernel(int kd_tree_node_index, float3* points, int k,
    gpuMaxHeap* maxHeaps, Kd_Tree_Node* kd_tree_nodes, int kdSize, int no)
{
    // Fixed per thread
    const int threadID = no * (blockDim.x * gridDim.x) + (blockDim.x * blockIdx.x + threadIdx.x);
    if (threadID >= datSize) return;
    const float3 query_point = points[threadID];
    extern __shared__ gpuMaxHeap maxHeapSM[];
    gpuMaxHeap* max_heap = &maxHeapSM[threadIdx.x];
    //max_heap->botIdx = 0;// What is wrong with you???????????
    int mhBI = 0; // Replace max_heap->botIdx

    // Depends on node index
    /*int curKdNIndex = kd_tree_node_index, mIdx = 0;
    float dist2 = 0;
    float3 median;
    Kd_Tree_Node kd_tree_node = kd_tree_nodes[curKdNIndex];
    
    int tmpIdx;*/

    // Start with current index already inside
    int stack[25] = { kd_tree_node_index }; // idk how much it would need
    int stacksize = 1;
    
    // mIdx sometimes goes nutshit - why?
    while (stacksize > 0) // Not empty
    {
        const int curKdNIndex = stack[--stacksize]; // Pop from stack
        if (curKdNIndex == -1 || curKdNIndex >= kdSize) continue;

        const Kd_Tree_Node kd_tree_node = kd_tree_nodes[curKdNIndex];
        const int mIdx = kd_tree_node.unprojected_pixel_index;
        if (mIdx > kdSize) printf("fuck");
        const float3 median = points[mIdx];

        const float dist2 = (query_point.x - median.x) * (query_point.x - median.x) + (query_point.y - median.y) * (query_point.y - median.y) + (query_point.z - median.z) * (query_point.z - median.z);

        // Emplace to maxheap
        const _mhElement x{ dist2, mIdx };
        _mhElement tmp;
        //x.first = dist2; x.second = mIdx;
        int tmpIdx = mhBI;
        max_heap->datas[mhBI++] = x;

        //for (int i = 0; i < mhBI; i++)
        //{
        //    if (max_heap->datas[i].second > datSize) printf("#%d (%f, %d) / ", i, max_heap->datas[i].first, max_heap->datas[i].second); // Sometimes the point index goes apeshit
        //}
        
        // Move the new value to appropriate location
        while (tmpIdx >= 1 && max_heap->datas[tmpIdx].first >= max_heap->datas[tmpIdx - 1].first)
        {
            SWAP(max_heap->datas[tmpIdx], max_heap->datas[tmpIdx - 1], tmp)
            tmpIdx--;
        } // What is wrong with you?????????

        // Pop from maxheap
        if (mhBI > k) {
            mhBI--;
            for (int i = 0; i < mhBI; i++)
                max_heap->datas[i] = max_heap->datas[i + 1]; // YOU were the culprit MF
        }

        // Exit conditions
        const float medMinQuer[3] = { median.x - query_point.x, median.y - query_point.y, median.z - query_point.z };
        const float dist2sib = medMinQuer[kd_tree_node.partitioning_axis];

        const int next1 = dist2sib > 0 ? kd_tree_node.left_child_index : kd_tree_node.right_child_index;
        const int next2 = dist2sib > 0 ? kd_tree_node.right_child_index : kd_tree_node.left_child_index;
        const int mask2 = (max_heap->datas[0].first > dist2sib * dist2sib); // 1 or 0

        stack[stacksize++] = next1;
        stack[stacksize++] = next2;
        stacksize += mask2 - 1; // mask2 == 1 -> OK, mask2 == 0 -> stacksize--;

        // This part goes first
        /*if (dist2sib > 0) {
            stack[stacksize++] = kd_tree_node.left_child_index;
            if (max_heap->datas[0].first > dist2sib * dist2sib) stack[stacksize++] = kd_tree_node.right_child_index; // This part goes later
        }
        else {
            stack[stacksize++] = kd_tree_node.right_child_index;
            if (max_heap->datas[0].first > dist2sib * dist2sib) stack[stacksize++] = kd_tree_node.left_child_index; // This part goes later
        }*/
    }

    // Copy data to global memory
    maxHeaps[threadID].botIdx = mhBI;
    for (int i = 0; i < mhBI; i++)
    {
        maxHeaps[threadID].datas[i] = max_heap->datas[i];
    }
    
    //printf("FINAL\n");
    /*if (true || threadID == 0)
    {
        for (int i = 0; i < 101; i++)
            printf("#%d (%f, %d)\n", i, max_heap->datas[i].first, max_heap->datas[i].second);
    }*/
    //printf("%d\n", mhBI); // Why are they finding 2 instead of 1? and wtf they are so slow
    //printf("%d\n", ssMax);
}

// avgDist: Memory space to save results, points: copy unprojected_points.point_wc, k: points to find
__global__ void computeAvgKernel(float* avgDist, float3* points, int k, gpuMaxHeap* queues)
{
    //printf("111");
    int threadID = blockDim.x * blockIdx.x + threadIdx.x;
    int n_points_counted = 0;
    double sum_of_distances = 0.0;

    // 찾으려는 점, 찾을 개수(k+1), 최대 거리(제곱)
    // Find nearest points
    //gpuMaxHeap queue = queues[threadID]; // New type for GPU usage
    int botIdx = queues[threadID].botIdx;

    int nearestPts[ptsToFind + 3]; // This has queue.botIdx elements
    for (int i = 0; i < botIdx; i++)
        nearestPts[i] = queues[threadID].datas[i].second;
    //printf("222");

    int ix = 0;
    for (int& iter : nearestPts) {
        if (ix++ >= botIdx) break; // Array has 103 elements - need to break out
        if (iter == threadID) continue;
        double axis_distance[3] = { points[iter].x - points[threadID].x, points[iter].y - points[threadID].y, points[iter].z - points[threadID].z };
        sum_of_distances += sqrt(axis_distance[0] * axis_distance[0] + axis_distance[1] * axis_distance[1] + axis_distance[2] * axis_distance[2]);
        n_points_counted++;
    }
    //printf("333");

    if (n_points_counted != k) {
        printf("^^^ ERROR: %d != %d\n", n_points_counted, k);
        printf("qu = %d\n", threadID);
        for (int i = 0; i < botIdx; i++) {
            printf("%d\n", nearestPts[i]);
        }
    }
    //printf("444");
    avgDist[threadID] = sum_of_distances / n_points_counted;
    //printf("#%d (%f) / ", threadID, sum_of_distances / n_points_counted);
}

void RGBD_Image_Filtering::compute_average_distances_to_k_nearest_points() {
    // Run kernel & get/set datas between GPU & CPU
    // Malloc avgDist & points
    // Result is saved in unprojected_points.ave_distance

    constexpr int strCnt = 2;
    cudaStream_t streams[strCnt];
    for (int i = 0; i < strCnt; i++)
        cudaStreamCreate(&streams[i]);

    float* results;
    cudaMallocAsync(&results, datSize * sizeof(float), streams[0]);
    float3* pts;
    cudaMallocAsync(&pts, datSize * sizeof(float3), streams[1]);
    size_t ptSize = unprojected_points.point_wc.size() * sizeof(Vec3f); // Alignment is same as float3, hope it works
    cudaMemcpyAsync(pts, unprojected_points.point_wc.data(), ptSize, cudaMemcpyHostToDevice, streams[1]);

    Kd_Tree_Node* kdt;
    size_t kdtSize = kd_tree.getLength() * sizeof(Kd_Tree_Node);
    cudaMallocAsync(&kdt, kdtSize, streams[0]);
    cudaMemcpyAsync(kdt, kd_tree.getTreePtr(), kdtSize, cudaMemcpyHostToDevice, streams[0]);

    gpuMaxHeap* gpuMH;
    size_t mhSize = datSize * sizeof(gpuMaxHeap);
    cudaMallocAsync(&gpuMH, mhSize, streams[1]);

    cudaDeviceSynchronize();

    // 시작: 노드 인덱스 0, 찾을 점, 찾을 개수(k+1)
    // WHY WON'T YOU RUN
    // Point count: originally 100

    // Use 100% shared memory - 100KB per block
    // maxheap size = 4 + (ptsToFind+2) * 8
    // 100 pts -> maxheap = 804B -> max 120 threads per block
    constexpr int smSize = 101376; // Max 99KB?
    cudaFuncSetAttribute(findNearestKernel, cudaFuncAttributeMaxDynamicSharedMemorySize, smSize);
    
    // datSize / tbSize == 2160 == 67.5 * 128
    // If points = 100 -> 120 threads per block
    // If points = 12 -> maxheap = 116B -> 873 threads per block, 19 iterations
    for (int i = 0; i < 19; i++)
    {
        printf("%d", kd_tree.getLength());
        findNearestKernel <<< 128, 873, smSize >>> (0, pts, config.n_nearest_points_to_find + 1, gpuMH, kdt, kd_tree.getLength(), i);
        GETERROR
        cudaDeviceSynchronize();
        printf("%d\n", i);
    }

    //for (int i = 0; i < 8; i++)
    //{
    //    findNearestKernel <<< datSize / (tbSize * 100), tbSize / 16, 0, streams[i] >>> (0, pts, config.n_nearest_points_to_find + 1, gpuMH, kdt, kd_tree.getLength(), i * 2);
    //    findNearestKernel <<< datSize / (tbSize * 100), tbSize / 16, 0, streams[i] >>> (0, pts, config.n_nearest_points_to_find + 1, gpuMH, kdt, kd_tree.getLength(), i * 2 + 1);
    //    //findNearestKernel <<< 1, 1, 0, streams[i] >>> (0, pts, config.n_nearest_points_to_find + 1, gpuMH, kdt, kd_tree.getLength(), i * 2);
    //}
    // 128 * 120 * 27 = 768 * 540
    computeAvgKernel << < datSize / tbSize, tbSize >> > (results, pts, config.n_nearest_points_to_find, gpuMH);
    cudaDeviceSynchronize();
    /*for (int i = 0; i < 20; i++)
    {
        computeAvgKernel << < datSize / tbSize, tbSize / 20 >> > (results, pts, config.n_nearest_points_to_find, gpuMH);
        cudaDeviceSynchronize();
    }*/
    printf("[%d]", cudaGetLastError());
    cudaDeviceSynchronize();

    // Need to get it working fast
    // Use Nsight to find out?
    // How to get them running all at once?
    cudaMemcpy(unprojected_points.ave_distance.data(), results, datSize * sizeof(float), cudaMemcpyDeviceToHost);
    GETERROR

    for (int i = 0; i < strCnt; i++)
        cudaStreamDestroy(streams[i]);

    cudaFree(results);
    GETERROR
    cudaFree(pts);
    GETERROR
    cudaFree(kdt);
    GETERROR
    cudaFree(gpuMH);
    GETERROR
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

    // Create output directory
    // Doesn't care whether the dir exist
    CreateDirectoryA(config.output_file_directory, NULL);

    sprintf(fnTex, "%s\\outlier_list", t.c_str());
    sprintf(filename, "%s\\outlier_list_fr_%05d", config.output_file_directory, frame_id);
    sprintf(fnDepth, "%s\\outlier_list", d.c_str());
    for (auto iter = ref_images.begin(); iter != ref_images.end(); iter++) {
        camNo = *iter;
        sprintf(string_tmp, "_c_%03d", *iter);
        strcat(fnTex, string_tmp);
        strcat(filename, string_tmp);
        strcat(fnDepth, string_tmp);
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

    std::ofstream fil;
    if (config.output_texture_yuv) {
        std::cout << "Output survivors' textures to yuv..." << std::endl;
        if (!CreateDirectoryA(t.c_str(), NULL) && GetLastError() != ERROR_ALREADY_EXISTS)
        {
            std::cout << "Failed to create output directory for depths" << std::endl;
            return;
        }

        // For textures
        sprintf(string_tmp, "%s_reverse_tex.yuv", fnTex);
        fil.open(string_tmp, std::ios::app | std::ios::binary);

        // 1. Write all Y
        for (int y = 0; y < yLen; y++)
        {
            for (int x = 0; x < xLen; x++)
            {
                int idx = y * xLen + x;
                uint8_t Y = 0;
                if (!DISCARD_COLOR || !unprojected_points.outlier[idx]) // Not outlier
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
                if (!DISCARD_COLOR || !unprojected_points.outlier[idx]) // Not outlier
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
                if (!DISCARD_COLOR || !unprojected_points.outlier[idx]) // Not outlier
                {
                    Vec3f yuv = calYUV(unprojected_points.pixel_info[idx].color);
                    V = (uint8_t)(yuv[2] + 128.5);
                }
                fil.write(reinterpret_cast<const char*>(&V), sizeof(uint8_t));
            }
        }
        fil.close();
    }

    if (config.output_depth_yuv) {
        std::cout << "Output survivors' depths to yuv..." << std::endl;
        if (!CreateDirectoryA(d.c_str(), NULL) && GetLastError() != ERROR_ALREADY_EXISTS)
        {
            std::cout << "Failed to create output directory for depths" << std::endl;
            return;
        }

        // For depths
        sprintf(string_tmp, "%s_reverse_depth.yuv", fnDepth);
        fil.open(string_tmp, std::ios::app | std::ios::binary);

        // 1. Write all Y (depths)
        for (int y = 0; y < yLen; y++)
        {
            for (int x = 0; x < xLen; x++)
            {
                int idx = y * xLen + x;
                uint16_t Y = 0;
                if (!unprojected_points.outlier[idx]) // Not outlier
                {
                    TYP depth = calDepth(unprojected_points.point_wc[idx], camNo);
                    Y = (uint16_t)depth;
                }
                fil.write(reinterpret_cast<const char*>(&Y), sizeof(uint16_t));
            }
        }

        // 2. Write remaining values (all 32768)
        uint16_t tmp = 32768;
        for (int i = 0; i < datSize / 2; i++)
            fil.write(reinterpret_cast<const char*>(&tmp), sizeof(uint16_t));
        fil.close();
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
    //unprojected_points.n_points = unprojected_points.read_points(ref_images, config); // For obj
    unprojected_points.n_points = unprojected_points.readPointsYUV(ref_images, config, frame_id); // For YUV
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