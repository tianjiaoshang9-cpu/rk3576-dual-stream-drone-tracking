#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

struct DmaFrame {
    uint32_t index = 0;
    int dmabuf_fd = -1;       // 零拷贝核心：直接传给 RGA / MPP
    void* vir_addr = nullptr; // 可选映射地址：用于调试存图或 CPU 检查
    size_t bytes_used = 0;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride = 0;      // bytesperline，传给 RGA wstride 时必须对齐它
    uint64_t seq = 0;
    int64_t timestamp_ns = 0;
};

class V4L2Camera : public std::enable_shared_from_this<V4L2Camera> {
public:
    static std::shared_ptr<V4L2Camera> create(const std::string& device,
                                              uint32_t width,
                                              uint32_t height,
                                              uint32_t buffer_count = 6);
    ~V4L2Camera();

    V4L2Camera(const V4L2Camera&) = delete;
    V4L2Camera& operator=(const V4L2Camera&) = delete;

    bool start();
    void stop();

    // 带超时的取帧接口；返回的 shared_ptr 析构时会自动 QBUF 归还给内核
    std::shared_ptr<DmaFrame> dequeue(int timeout_ms = 200);

    uint32_t width() const { return width_; }
    uint32_t height() const { return height_; }
    uint32_t stride() const { return stride_; }

private:
    struct InternalBuffer {
        int dmabuf_fd = -1;
        void* vir_addr = nullptr;
        size_t length = 0;
    };

    V4L2Camera(std::string device, uint32_t width, uint32_t height, uint32_t buffer_count);
    void requeue(uint32_t index);

    std::string device_;
    uint32_t width_ = 0;
    uint32_t height_ = 0;
    uint32_t stride_ = 0;
    uint32_t num_planes_ = 1;
    uint32_t buffer_count_ = 6;

    int fd_ = -1;
    bool streaming_ = false;
    uint64_t frame_seq_ = 0;
    std::mutex io_mtx_;
    std::vector<InternalBuffer> buffers_;
};