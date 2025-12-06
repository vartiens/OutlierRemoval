#define _CRT_SECURE_NO_WARNINGS

#include "kd_tree_point_cloud.h"

void Kd_Tree::insertion_sort_for_select(int* indices, int n, int axis) {
    int tmp;
    for (int i = 1; i < n; i++) {
        tmp = indices[i];
        int j = i;
        while ((j > 0) && (point_wc[tmp][axis] < point_wc[indices[j - 1]][axis])) {
            indices[j] = indices[j - 1];
            j--;
        }
        indices[j] = tmp;
    }
}

#define SELECT_MINIMUM_SIZE 64
float Kd_Tree::find_the_k_th_out_of_n_elements_indices(int* indices, int n, int k, int axis) {
    // counting from 0 meaning that 0 <= k <= n-1
    int* buffer = new(std::nothrow) int[n];
    if (buffer == nullptr) {
        std::cout << "[Error] memory allocation failed in find_the_k_th_out_of_n_elements_indices!" << std::endl;
        exit(-1);
    }

    if (n <= SELECT_MINIMUM_SIZE) {
        insertion_sort_for_select(indices, n, axis);
        return point_wc[indices[k]][axis];
    }
    for (int seg = 0; seg < n / 5; seg++) {
        int five_indices[5];
        for (int i = 0; i < 5; i++) five_indices[i] = *(indices + 5 * seg + i);
        insertion_sort_for_select(five_indices, 5, axis);
        buffer[seg] = five_indices[2];
    }
    float value_median = find_the_k_th_out_of_n_elements_indices(buffer, n / 5, ((n / 5) - 1) / 2, axis);

    int n1 = 0, n3 = 0;
    for (int i = 0; i < n; i++) {
        if (point_wc[indices[i]][axis] < value_median) {
            buffer[n1++] = indices[i];
        }
        else if (point_wc[indices[i]][axis] > value_median) {
            buffer[n - 1 - n3++] = indices[i];
        }
    }
    float result;
    if (k < n1)
        result = find_the_k_th_out_of_n_elements_indices(buffer, n1, k, axis);
    else if (k < n - n3) // n - n3 = n1 +n2
        result = value_median;
    else // k - n1 - n2 = k - n + n3 
        result = find_the_k_th_out_of_n_elements_indices(buffer + n - n3, n3, k - n + n3, axis);

    delete[] buffer;
    return result;
}

void Kd_Tree::partition_indices(int* indices, int n, float value_mid, int axis) {
    int index_equal = 0;
    for (int i = 0; i < n; i++) {
        if (point_wc[indices[i]][axis] < value_mid)
            index_equal++;
    }
    int* indices_tmp = new(std::nothrow) int[n];
    if (indices_tmp == nullptr) {
        std::cout << "[Error] memory allocation failed in partition_indices!" << std::endl;
        exit(-1);
    }
    memcpy(indices_tmp, indices, sizeof(int) * n);
    int index_smaller = 0, index_larger = n - 1;
    for (int i = 0; i < n; i++) {
        if (point_wc[indices_tmp[i]][axis] < value_mid)
            indices[index_smaller++] = indices_tmp[i];
        else if (point_wc[indices_tmp[i]][axis] > value_mid)
            indices[index_larger--] = indices_tmp[i];
        else // equal
            indices[index_equal++] = indices_tmp[i];
    }
    delete[] indices_tmp;
}

void Kd_Tree::_build_kd_tree(int* indices, int n_points, int axis) {
    if (n_points <= 0) return;

    if (!DO_SELECT_FOR_PERFORMANCE) {
        std::sort(indices, indices + n_points, [&](const int index1, const int index2) -> bool {
            return point_wc[index1][axis] < point_wc[index2][axis]; });
    }
    const int mid = (n_points - 1) / 2;

    if (DO_SELECT_FOR_PERFORMANCE) {
        float value_mid = find_the_k_th_out_of_n_elements_indices(indices, n_points, mid, axis); // the mid_th counting from 0
        partition_indices(indices, n_points, value_mid, axis);
    }

    const int cur_node_index = (int) kd_tree_nodes.size();
    Kd_Tree_Node kd_tree_node;
    kd_tree_node.partitioning_axis = axis;
    kd_tree_node.unprojected_pixel_index = indices[mid];
    kd_tree_nodes.push_back(kd_tree_node);

    const int left_child_index_tmp = (int) kd_tree_nodes.size();
    _build_kd_tree(indices, mid, (axis + 1) % 3);

    if (left_child_index_tmp == kd_tree_nodes.size()) {
        kd_tree_nodes[cur_node_index].left_child_index = -1;
    }
    else {
        kd_tree_nodes[cur_node_index].left_child_index = left_child_index_tmp;
    }

    const int right_child_index_tmp = (int) kd_tree_nodes.size();
    _build_kd_tree(indices + mid + 1, n_points - mid - 1, (axis + 1) % 3);

    if (right_child_index_tmp == kd_tree_nodes.size()) {
        kd_tree_nodes[cur_node_index].right_child_index = -1;
    }
    else {
        kd_tree_nodes[cur_node_index].right_child_index = right_child_index_tmp;
    }
}

void Kd_Tree::_find_k_nearest_pixels(int kd_tree_node_index, const Vec3f& query_point, int k,
    MaxHeap& max_heap) const {
    if (kd_tree_node_index == -1 || kd_tree_node_index >= kd_tree_nodes.size()) return;
    if (k <= 0) return;

    const Kd_Tree_Node& kd_tree_node = kd_tree_nodes[kd_tree_node_index];

    const Vec3f& median = point_wc[kd_tree_node.unprojected_pixel_index];

    const float distance2 = squared_distance(query_point, median);
    max_heap.emplace(distance2, kd_tree_node.unprojected_pixel_index);

    if (max_heap.size() > k) {
        max_heap.pop();
    }

    const bool isLower = query_point[kd_tree_node.partitioning_axis] < median[kd_tree_node.partitioning_axis];
    if (isLower) {
        _find_k_nearest_pixels(kd_tree_node.left_child_index, query_point, k, max_heap);
    }
    else {
        _find_k_nearest_pixels(kd_tree_node.right_child_index, query_point, k, max_heap);
    }

    const float distance_to_siblings = median[kd_tree_node.partitioning_axis] - query_point[kd_tree_node.partitioning_axis];
    if (max_heap.top().first > distance_to_siblings * distance_to_siblings) {
        if (isLower) {
            _find_k_nearest_pixels(kd_tree_node.right_child_index, query_point, k, max_heap);
        }
        else {
            _find_k_nearest_pixels(kd_tree_node.left_child_index, query_point, k, max_heap);
        }
    }
}

void Kd_Tree::_fnbd(int kd_tree_node_index, const Vec3f& query_point, float radius, MaxHeap& max_heap) const
{
    if (kd_tree_node_index == -1 || kd_tree_node_index >= kd_tree_nodes.size()) return;

    const Kd_Tree_Node& kd_tree_node = kd_tree_nodes[kd_tree_node_index];
    // If this is outlier(DEL), just return
    // It doesn't matter if it's MOVE or DEL, they don't deserve it
    if (outlier[kd_tree_node.unprojected_pixel_index] > 1) return;
    if (max_heap.size() > SIZELIMIT) return; // Time limit

    const Vec3f& median = point_wc[kd_tree_node.unprojected_pixel_index];

    const float distance2 = squared_distance(query_point, median);
    max_heap.emplace(distance2, kd_tree_node.unprojected_pixel_index);

    if (distance2 > radius) { // New pop condition - Far than set radius
        max_heap.pop();
    }

    const bool isLower = query_point[kd_tree_node.partitioning_axis] < median[kd_tree_node.partitioning_axis];
    if (isLower) {
        _fnbd(kd_tree_node.left_child_index, query_point, radius, max_heap);
    }
    else {
        _fnbd(kd_tree_node.right_child_index, query_point, radius, max_heap);
    }

    const float distance_to_siblings = median[kd_tree_node.partitioning_axis] - query_point[kd_tree_node.partitioning_axis];
    if (radius > distance_to_siblings * distance_to_siblings) { // Now go by radius
        if (isLower) {
            _fnbd(kd_tree_node.right_child_index, query_point, radius, max_heap);
        }
        else {
            _fnbd(kd_tree_node.left_child_index, query_point, radius, max_heap);
        }
    }
}

void Kd_Tree::reset_kd_tree() {
    kd_tree_nodes.clear();
    point_wc.clear();
    n_points = 0;
}

void Kd_Tree::set_unprojected_points(const std::vector<Vec3f>& point_wc, int n_unprojected_points) {
    this->point_wc = point_wc;
    this->n_points = n_unprojected_points;
}

void Kd_Tree::setOutlier(const std::vector<outlierType>& outlier)
{
    this->outlier = outlier;
}

void Kd_Tree::build_kd_tree() {
    std::vector<int> indices(n_points);
    std::iota(indices.begin(), indices.end(), 0);
    _build_kd_tree(indices.data(), n_points, 0);
}

std::vector<int> Kd_Tree::find_k_nearest_pixels(
    const Vec3f& query_point, int k, float& max_distance2)
    const {
    MaxHeap queue;

    _find_k_nearest_pixels(0, query_point, k, queue);
    std::vector<int> result(queue.size());
    max_distance2 = 0;
    for (int i = 0; i < result.size(); i++) {
        const auto& p = queue.top();
        result[i] = p.second;
        max_distance2 = std::max(max_distance2, p.first);
        queue.pop();
    }
    return result;
}

std::vector<int> Kd_Tree::findNearestbyDist(
    const Vec3f& query_point, float radius)
    const {
    MaxHeap queue;

    _fnbd(0, query_point, radius, queue);
    std::vector<int> result(queue.size());
    for (int i = 0; i < result.size(); i++) {
        const auto& p = queue.top();
        result[i] = p.second;
        queue.pop();
    }
    return result;
}

//int Kd_Tree::compute_average_distance_to_k_nearest_pixels(const Vec3f& query_point,
//    int k, float& ave_distance) const {
//    MaxHeap queue;
//    _find_k_nearest_pixels(0, query_point, k, queue);
//
//    int k_found = queue.size();
//    if (k_found == 0) return FLT_MAX;
//
//    ave_distance = 0.0f;
//    for (int i = 0; i < k_found; i++) {
//        const auto& p = queue.top();
//        ave_distance += sqrt(p.first);
//        queue.pop();
//    }
//    return ave_distance / (float)k_found;
//}