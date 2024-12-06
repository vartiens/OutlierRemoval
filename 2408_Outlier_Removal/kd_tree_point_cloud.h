#pragma once

#include "base_types.h"
#include<cuda_runtime.h>

#define SWAP(a, b, tmp) (tmp) = (a); (a) = (b); (b) = (tmp);
constexpr int ptsToFind = 12; // For max performance

inline float squared_distance(const Vec3f& p1, const Vec3f& p2) {
    float tmp_flt = (p1[0] - p2[0]) * (p1[0] - p2[0]) + (p1[1] - p2[1]) * (p1[1] - p2[1]) 
        + (p1[2] - p2[2]) * (p1[2] - p2[2]);
    return tmp_flt;
}

struct Kd_Tree_Node {
    int partitioning_axis;           //  X = 0, Y = 1, Z = 2
    int unprojected_pixel_index;
    int left_child_index;
    int right_child_index;

    Kd_Tree_Node() : partitioning_axis(-1), unprojected_pixel_index(-1), left_child_index(-1), right_child_index(-1) {}
};

struct _mhElement { // For whatever reason they use this
    float first;
    int second;
};

struct gpuMaxHeap { // One element of a maxheap
    int botIdx = 0; // Index of bot + 1
    _mhElement datas[ptsToFind + 2]; // Index of top is always 0, Need +2 space - finding k+1 points & another 1 elem.
};

#define DO_SELECT_FOR_PERFORMANCE 1
class Kd_Tree {
private:
    std::vector<Kd_Tree_Node> kd_tree_nodes;
    std::vector<Vec3f> point_wc;   
    int n_points;

    using MaxHeap = std::priority_queue<std::pair<float, int>>;
    void insertion_sort_for_select(int* indices, int n, int axis);
    float find_the_k_th_out_of_n_elements_indices(int* indices, int n, int k, int axis);
    void partition_indices(int* indices, int n, float value_mid, int axis);

    void _build_kd_tree(int* indices, int n_points, int axis);
    void _find_k_nearest_pixels(int kd_tree_node_index, const Vec3f& query_point, int k,
        MaxHeap& max_heap) const;
public:
    Kd_Tree() : n_points{ 0 } {}

    void reset_kd_tree();
    void set_unprojected_points(const std::vector<Vec3f>& point_wc, int n_pixels);
    void build_kd_tree();
    size_t getLength();
    std::vector<int> find_k_nearest_pixels(const Vec3f& query_point, int k, float& max_distance2) const;
    Kd_Tree_Node* getTreePtr() { return kd_tree_nodes.data(); }
    //int compute_average_distance_to_k_nearest_pixels(const Vec3f& query_point,
    //    int k, float& ave_distance) const;
};
