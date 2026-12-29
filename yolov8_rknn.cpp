#include "yolov8_rknn.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>

namespace {

inline int8_t quantizeToInt8(float val, float scale, int32_t zp) {
    if (scale <= 0.0f) return -128;
    long q = std::lround(val / scale) + zp;
    return static_cast<int8_t>(std::clamp(q, -128L, 127L));
}

inline float dequantizeFromInt8(int8_t q, float scale, int32_t zp) {
    return (static_cast<float>(q) - static_cast<float>(zp)) * scale;
}

// 兼容零拷贝原生 NC1HWC2 ([N, C1, H, W, C2]) 与标准 NCHW ([N, C, H, W]) 内存读取
inline int8_t readInt8Elem(const int8_t* ptr, const rknn_tensor_attr& attr, int c, int y, int x) {
    const int grid_h   = static_cast<int>(attr.dims[2]);
    const int grid_w   = static_cast<int>(attr.dims[3]);
    const int h_stride = (attr.h_stride > 0) ? static_cast<int>(attr.h_stride) : grid_h;
    const int w_stride = (attr.w_stride > 0) ? static_cast<int>(attr.w_stride) : grid_w;

    if (attr.fmt == RKNN_TENSOR_NC1HWC2) {
        const int c2     = static_cast<int>(attr.dims[4]);
        const int c1     = c / c2;
        const int c2_idx = c % c2;
        const size_t idx = static_cast<size_t>((c1 * h_stride + y) * w_stride + x) * static_cast<size_t>(c2)
                           + static_cast<size_t>(c2_idx);
        return ptr[idx];
    }
    const size_t idx = static_cast<size_t>(c * h_stride + y) * static_cast<size_t>(w_stride)
                       + static_cast<size_t>(x);
    return ptr[idx];
}

float calcIoU(const Detection& a, const Detection& b) {
    float xx1 = std::max(a.x1, b.x1), yy1 = std::max(a.y1, b.y1);
    float xx2 = std::min(a.x2, b.x2), yy2 = std::min(a.y2, b.y2);
    float inter = std::max(0.0f, xx2 - xx1) * std::max(0.0f, yy2 - yy1);
    float area_a = std::max(0.0f, a.x2 - a.x1) * std::max(0.0f, a.y2 - a.y1);
    float area_b = std::max(0.0f, b.x2 - b.x1) * std::max(0.0f, b.y2 - b.y1);
    float uni = area_a + area_b - inter;
    return (uni > 1e-5f) ? (inter / uni) : 0.0f;
}

} // namespace

Yolov8Rknn::~Yolov8Rknn() {
    if (ctx_) {
        for (auto* mem : out_mems_) {
            if (mem) rknn_destroy_mem(ctx_, mem);
        }
        rknn_destroy(ctx_);
        ctx_ = 0;
    }
}

bool Yolov8Rknn::init(const std::string& model_path, rknn_core_mask core_mask) {
    std::ifstream file(model_path, std::ios::binary | std::ios::ate);
    if (!file.good()) {
        std::cerr << "[RKNN] Failed to open model: " << model_path << "\n";
        return false;
    }
    size_t model_size = static_cast<size_t>(file.tellg());
    file.seekg(0, std::ios::beg);
    std::vector<uint8_t> model_data(model_size);
    file.read(reinterpret_cast<char*>(model_data.data()), static_cast<std::streamsize>(model_size));

    if (rknn_init(&ctx_, model_data.data(), static_cast<uint32_t>(model_size), 0, nullptr) != RKNN_SUCC) {
        std::cerr << "[RKNN] rknn_init failed!\n";
        return false;
    }
    rknn_set_core_mask(ctx_, core_mask);

    if (rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io_num_, sizeof(io_num_)) != RKNN_SUCC) {
        return false;
    }

    // 1. pass_through 必须为 0：由 NPU 输入硬件从 DMA 内存读取 UINT8 并自动完成 INT8 零点偏移转换
    std::memset(&in_attr_, 0, sizeof(in_attr_));
    in_attr_.index = 0;
    rknn_query(ctx_, RKNN_QUERY_INPUT_ATTR, &in_attr_, sizeof(in_attr_));
    in_attr_.type = RKNN_TENSOR_UINT8;
    in_attr_.fmt = RKNN_TENSOR_NHWC;
    in_attr_.pass_through = 0;

    if (in_attr_.n_dims >= 3) {
        model_h_ = static_cast<int>(in_attr_.dims[1]);
        model_w_ = static_cast<int>(in_attr_.dims[2]);
    }

    // 2. 为 9 个输出张量分配内核 DMA 内存并永久绑定（保持驱动原生 NC1HWC2 属性）
    out_attrs_.resize(io_num_.n_output);
    out_mems_.resize(io_num_.n_output, nullptr);
    for (uint32_t i = 0; i < io_num_.n_output; ++i) {
        std::memset(&out_attrs_[i], 0, sizeof(rknn_tensor_attr));
        out_attrs_[i].index = i;
        rknn_query(ctx_, RKNN_QUERY_OUTPUT_ATTR, &out_attrs_[i], sizeof(rknn_tensor_attr));

        out_mems_[i] = rknn_create_mem(ctx_, out_attrs_[i].size_with_stride);
        if (!out_mems_[i] || rknn_set_io_mem(ctx_, out_mems_[i], &out_attrs_[i]) != RKNN_SUCC) {
            std::cerr << "[RKNN] Failed to bind zero-copy output mem[" << i << "]\n";
            return false;
        }
    }

    std::ifstream lf("../model/labels.txt");
    std::string line;
    while (std::getline(lf, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (!line.empty()) labels_.push_back(line);
    }
    if (labels_.empty()) {
        labels_ = {"quadcopter", "drone"};
    }

    std::cout << "[RKNN-ZeroCopy] Loaded " << model_path << " | input=" << model_w_ << "x" << model_h_
              << "x3 | outputs=" << io_num_.n_output
              << " | out_fmt=" << (out_attrs_[0].fmt == RKNN_TENSOR_NC1HWC2 ? "NC1HWC2" : "NCHW") << "\n";
    return true;
}

bool Yolov8Rknn::infer(int worker_id, PooledFrame& frame, const LetterboxInfo& lb,
                       std::vector<Detection>& dets, float conf_thresh, float nms_thresh,
                       double* npu_ms, double* post_ms) {
    dets.clear();
    if (worker_id < 0 || worker_id > 1 || !frame.mem[worker_id]) return false;

    auto t0 = std::chrono::steady_clock::now();
    rknn_tensor_mem* in_mem = frame.mem[worker_id];

    rknn_mem_sync(ctx_, in_mem, RKNN_MEMORY_SYNC_TO_DEVICE);

    if (rknn_set_io_mem(ctx_, in_mem, &in_attr_) != RKNN_SUCC) {
        return false;
    }

    if (rknn_run(ctx_, nullptr) != RKNN_SUCC) {
        return false;
    }
    auto t1 = std::chrono::steady_clock::now();

    for (uint32_t i = 0; i < io_num_.n_output; ++i) {
        rknn_mem_sync(ctx_, out_mems_[i], RKNN_MEMORY_SYNC_FROM_DEVICE);
    }

    postProcessInt8(lb, dets, conf_thresh, nms_thresh);
    auto t2 = std::chrono::steady_clock::now();

    if (npu_ms)  *npu_ms  = std::chrono::duration<double, std::milli>(t1 - t0).count();
    if (post_ms) *post_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
    return true;
}

void Yolov8Rknn::postProcessInt8(const LetterboxInfo& lb, std::vector<Detection>& dets,
                                 float conf_thresh, float nms_thresh) {
    if (io_num_.n_output != 9) return;

    std::vector<Detection> candidates;
    constexpr int kStrides[3] = {8, 16, 32};

    for (int branch = 0; branch < 3; ++branch) {
        const int box_idx = branch * 3;
        const int cls_idx = branch * 3 + 1;
        const int sum_idx = branch * 3 + 2;
        const int stride  = kStrides[branch];

        const auto& box_attr = out_attrs_[box_idx];
        const auto& cls_attr = out_attrs_[cls_idx];
        const auto& sum_attr = out_attrs_[sum_idx];

        const int grid_h = static_cast<int>(box_attr.dims[2]);
        const int grid_w = static_cast<int>(box_attr.dims[3]);

        const int box_total_ch = (box_attr.fmt == RKNN_TENSOR_NC1HWC2)
            ? static_cast<int>(box_attr.dims[1] * box_attr.dims[4])
            : static_cast<int>(box_attr.dims[1]);
        const int dfl_len = box_total_ch / 4;

        const int cls_total_ch = (cls_attr.fmt == RKNN_TENSOR_NC1HWC2)
            ? static_cast<int>(cls_attr.dims[1] * cls_attr.dims[4])
            : static_cast<int>(cls_attr.dims[1]);
        const int num_classes = std::min<int>(cls_total_ch, static_cast<int>(labels_.size()));

        const int8_t* box_ptr = static_cast<const int8_t*>(out_mems_[box_idx]->virt_addr);
        const int8_t* cls_ptr = static_cast<const int8_t*>(out_mems_[cls_idx]->virt_addr);
        const int8_t* sum_ptr = static_cast<const int8_t*>(out_mems_[sum_idx]->virt_addr);

        const int8_t sum_thresh_qnt = quantizeToInt8(conf_thresh, sum_attr.scale, sum_attr.zp);
        const int8_t cls_thresh_qnt = quantizeToInt8(conf_thresh, cls_attr.scale, cls_attr.zp);

        std::vector<float> dfl_buf(static_cast<size_t>(dfl_len));

        for (int y = 0; y < grid_h; ++y) {
            for (int x = 0; x < grid_w; ++x) {
                // 1. 按 NC1HWC2/NCHW 正确读取 score_sum 快速过滤背景网格
                if (readInt8Elem(sum_ptr, sum_attr, 0, y, x) < sum_thresh_qnt) continue;

                // 2. 整型查找最高置信度类别
                int best_cls = -1;
                int8_t best_qnt = -128;
                for (int c = 0; c < num_classes; ++c) {
                    int8_t q = readInt8Elem(cls_ptr, cls_attr, c, y, x);
                    if (q > best_qnt) {
                        best_qnt = q;
                        best_cls = c;
                    }
                }
                if (best_cls < 0 || best_qnt < cls_thresh_qnt) continue;

                float score = dequantizeFromInt8(best_qnt, cls_attr.scale, cls_attr.zp);

                // 3. 仅对候选网格读取 4 边 DFL 分布并反量化
                float dist[4] = {0.0f, 0.0f, 0.0f, 0.0f};
                for (int side = 0; side < 4; ++side) {
                    float max_v = -1e9f;
                    for (int k = 0; k < dfl_len; ++k) {
                        int ch = side * dfl_len + k;
                        int8_t q = readInt8Elem(box_ptr, box_attr, ch, y, x);
                        float v = dequantizeFromInt8(q, box_attr.scale, box_attr.zp);
                        dfl_buf[static_cast<size_t>(k)] = v;
                        if (v > max_v) max_v = v;
                    }
                    float exp_sum = 0.0f;
                    float acc = 0.0f;
                    for (int k = 0; k < dfl_len; ++k) {
                        float e = std::exp(dfl_buf[static_cast<size_t>(k)] - max_v);
                        exp_sum += e;
                        acc += e * static_cast<float>(k);
                    }
                    dist[side] = (exp_sum > 1e-6f) ? (acc / exp_sum) : 0.0f;
                }

                float bx1 = (static_cast<float>(x) + 0.5f - dist[0]) * static_cast<float>(stride);
                float by1 = (static_cast<float>(y) + 0.5f - dist[1]) * static_cast<float>(stride);
                float bx2 = (static_cast<float>(x) + 0.5f + dist[2]) * static_cast<float>(stride);
                float by2 = (static_cast<float>(y) + 0.5f + dist[3]) * static_cast<float>(stride);

                Detection d;
                d.class_id = best_cls;
                d.label = (best_cls < static_cast<int>(labels_.size()))
                              ? labels_[static_cast<size_t>(best_cls)]
                              : ("cls_" + std::to_string(best_cls));
                d.score = score;
                d.mx1 = std::clamp(bx1, 0.0f, static_cast<float>(model_w_));
                d.my1 = std::clamp(by1, 0.0f, static_cast<float>(model_h_));
                d.mx2 = std::clamp(bx2, 0.0f, static_cast<float>(model_w_));
                d.my2 = std::clamp(by2, 0.0f, static_cast<float>(model_h_));

                d.x1 = std::clamp((bx1 - lb.pad_x) / lb.scale, 0.0f, static_cast<float>(lb.src_w));
                d.y1 = std::clamp((by1 - lb.pad_y) / lb.scale, 0.0f, static_cast<float>(lb.src_h));
                d.x2 = std::clamp((bx2 - lb.pad_x) / lb.scale, 0.0f, static_cast<float>(lb.src_w));
                d.y2 = std::clamp((by2 - lb.pad_y) / lb.scale, 0.0f, static_cast<float>(lb.src_h));
                candidates.push_back(std::move(d));
            }
        }
    }

    std::sort(candidates.begin(), candidates.end(), [](const Detection& a, const Detection& b) {
        return a.score > b.score;
    });

    std::vector<bool> suppressed(candidates.size(), false);
    for (size_t i = 0; i < candidates.size(); ++i) {
        if (suppressed[i]) continue;
        dets.push_back(candidates[i]);
        for (size_t j = i + 1; j < candidates.size(); ++j) {
            if (!suppressed[j] && candidates[i].class_id == candidates[j].class_id) {
                if (calcIoU(candidates[i], candidates[j]) > nms_thresh) {
                    suppressed[j] = true;
                }
            }
        }
    }
}