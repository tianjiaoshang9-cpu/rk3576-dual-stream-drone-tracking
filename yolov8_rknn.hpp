#pragma once
#include "ring_pool.hpp"
#include "rknn_api.h"
#include <string>
#include <vector>

struct LetterboxInfo {
    int src_w = 1920;
    int src_h = 1080;
    float scale = 1.0f;
    int pad_x = 0;
    int pad_y = 0;
};

struct Detection {
    int class_id = -1;
    std::string label;
    float score = 0.0f;
    float x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f;     // 原图坐标系
    float mx1 = 0.0f, my1 = 0.0f, mx2 = 0.0f, my2 = 0.0f; // 640x640 模型坐标系
};

class Yolov8Rknn {
public:
    Yolov8Rknn() = default;
    ~Yolov8Rknn();

    bool init(const std::string& model_path, rknn_core_mask core_mask);
    rknn_context context() const { return ctx_; }
    size_t inputBytes() const { return in_attr_.size_with_stride; }

    // 零拷贝推理接口：worker_id 对应 0 或 1，直接绑定 PooledFrame 的 DMA 内存
    bool infer(int worker_id, PooledFrame& frame, const LetterboxInfo& lb,
               std::vector<Detection>& dets,
               float conf_thresh = 0.50f, float nms_thresh = 0.45f,
               double* npu_ms = nullptr, double* post_ms = nullptr);

private:
    void postProcessInt8(const LetterboxInfo& lb, std::vector<Detection>& dets,
                         float conf_thresh, float nms_thresh);

    rknn_context ctx_ = 0;
    rknn_input_output_num io_num_{};
    rknn_tensor_attr in_attr_{};
    std::vector<rknn_tensor_attr> out_attrs_;
    std::vector<rknn_tensor_mem*> out_mems_;
    std::vector<std::string> labels_;
    int model_w_ = 640;
    int model_h_ = 640;
};