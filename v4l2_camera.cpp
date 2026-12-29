#include "v4l2_camera.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace {

int xioctl(int fd, unsigned long request, void* arg) {
    int r = 0;
    do {
        r = ::ioctl(fd, request, arg);
    } while (r == -1 && errno == EINTR);
    return r;
}

} // namespace

std::shared_ptr<V4L2Camera> V4L2Camera::create(const std::string& device,
                                               uint32_t width,
                                               uint32_t height,
                                               uint32_t buffer_count) {
    return std::shared_ptr<V4L2Camera>(new V4L2Camera(device, width, height, buffer_count));
}

V4L2Camera::V4L2Camera(std::string device, uint32_t width, uint32_t height, uint32_t buffer_count)
    : device_(std::move(device)), width_(width), height_(height), buffer_count_(buffer_count) {}

V4L2Camera::~V4L2Camera() {
    stop();
}

bool V4L2Camera::start() {
    std::lock_guard<std::mutex> lock(io_mtx_);
    if (streaming_) {
        return true;
    }

    // 使用 O_NONBLOCK 配合 poll()，保证退出时不会被 DQBUF 永久卡死
    fd_ = ::open(device_.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
        std::cerr << "[V4L2] open " << device_ << " failed: " << std::strerror(errno) << "\n";
        return false;
    }

    // 1. 检查多平面采集能力
    v4l2_capability cap{};
    if (xioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) {
        std::cerr << "[V4L2] VIDIOC_QUERYCAP failed: " << std::strerror(errno) << "\n";
        stop();
        return false;
    }
    if (!(cap.device_caps & V4L2_CAP_VIDEO_CAPTURE_MPLANE)) {
        std::cerr << "[V4L2] device does not support VIDEO_CAPTURE_MPLANE\n";
        stop();
        return false;
    }

    // 2. 设置 MPLANE NV12 格式
    v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fmt.fmt.pix_mp.width = width_;
    fmt.fmt.pix_mp.height = height_;
    fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
    fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
    fmt.fmt.pix_mp.num_planes = 1;

    if (xioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
        std::cerr << "[V4L2] VIDIOC_S_FMT failed: " << std::strerror(errno) << "\n";
        stop();
        return false;
    }

    // 回读驱动实际协商的分辨率与行步长（stride）
    width_ = fmt.fmt.pix_mp.width;
    height_ = fmt.fmt.pix_mp.height;
    num_planes_ = fmt.fmt.pix_mp.num_planes;
    stride_ = fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    if (stride_ == 0) {
        stride_ = width_;
    }

    std::cout << "[V4L2] Negotiated: " << width_ << "x" << height_
              << " stride=" << stride_
              << " planes=" << num_planes_
              << " sizeimage=" << fmt.fmt.pix_mp.plane_fmt[0].sizeimage << "\n";

    // 3. 向驱动申请 MMAP 内核连续内存缓冲区
    v4l2_requestbuffers req{};
    req.count = buffer_count_;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_MMAP;

    if (xioctl(fd_, VIDIOC_REQBUFS, &req) < 0 || req.count < 3) {
        std::cerr << "[V4L2] VIDIOC_REQBUFS failed (got " << req.count << "): "
                  << std::strerror(errno) << "\n";
        stop();
        return false;
    }
    buffer_count_ = req.count;
    buffers_.resize(buffer_count_);

    // 4. 查询缓冲区 -> 导出 DMABUF fd -> 映射调试虚拟地址 -> 全部入队
    for (uint32_t i = 0; i < buffer_count_; ++i) {
        v4l2_buffer buf{};
        v4l2_plane planes[VIDEO_MAX_PLANES]{};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        buf.m.planes = planes;
        buf.length = num_planes_;

        if (xioctl(fd_, VIDIOC_QUERYBUF, &buf) < 0) {
            std::cerr << "[V4L2] VIDIOC_QUERYBUF[" << i << "] failed: " << std::strerror(errno) << "\n";
            stop();
            return false;
        }

        // 导出为 DMA-BUF 文件描述符，供 RGA / MPP 零拷贝使用
        v4l2_exportbuffer expbuf{};
        expbuf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        expbuf.index = i;
        expbuf.plane = 0;
        expbuf.flags = O_CLOEXEC | O_RDWR;

        if (xioctl(fd_, VIDIOC_EXPBUF, &expbuf) < 0) {
            std::cerr << "[V4L2] VIDIOC_EXPBUF[" << i << "] failed: " << std::strerror(errno) << "\n";
            stop();
            return false;
        }

        buffers_[i].dmabuf_fd = expbuf.fd;
        buffers_[i].length = planes[0].length;

        // 可选 mmap：仅用于调试存文件；正式零拷贝链路可不触发 CPU 访问
        void* addr = ::mmap(nullptr, planes[0].length, PROT_READ | PROT_WRITE,
                            MAP_SHARED, fd_, planes[0].m.mem_offset);
        if (addr == MAP_FAILED) {
            std::cerr << "[V4L2] mmap[" << i << "] failed: " << std::strerror(errno) << "\n";
            stop();
            return false;
        }
        buffers_[i].vir_addr = addr;

        if (xioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
            std::cerr << "[V4L2] initial VIDIOC_QBUF[" << i << "] failed: "
                      << std::strerror(errno) << "\n";
            stop();
            return false;
        }
    }

    // 5. 启动采集流
    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (xioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
        std::cerr << "[V4L2] VIDIOC_STREAMON failed: " << std::strerror(errno) << "\n";
        stop();
        return false;
    }

    streaming_ = true;
    return true;
}

std::shared_ptr<DmaFrame> V4L2Camera::dequeue(int timeout_ms) {
    int local_fd = -1;
    {
        std::lock_guard<std::mutex> lock(io_mtx_);
        if (!streaming_ || fd_ < 0) {
            return nullptr;
        }
        local_fd = fd_;
    }

    pollfd pfd{};
    pfd.fd = local_fd;
    pfd.events = POLLIN;
    int ret = ::poll(&pfd, 1, timeout_ms);
    if (ret <= 0) {
        // 0 = 超时，-1 = 信号中断或错误
        return nullptr;
    }

    std::lock_guard<std::mutex> lock(io_mtx_);
    if (!streaming_ || fd_ < 0) {
        return nullptr;
    }

    v4l2_buffer buf{};
    v4l2_plane planes[VIDEO_MAX_PLANES]{};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.m.planes = planes;
    buf.length = num_planes_;

    if (xioctl(fd_, VIDIOC_DQBUF, &buf) < 0) {
        if (errno != EAGAIN) {
            std::cerr << "[V4L2] VIDIOC_DQBUF failed: " << std::strerror(errno) << "\n";
        }
        return nullptr;
    }

    const uint32_t idx = buf.index;
    auto* raw_frame = new DmaFrame{};
    raw_frame->index = idx;
    raw_frame->dmabuf_fd = buffers_[idx].dmabuf_fd;
    raw_frame->vir_addr = buffers_[idx].vir_addr;
    raw_frame->bytes_used = planes[0].bytesused > 0 ? planes[0].bytesused : buffers_[idx].length;
    raw_frame->width = width_;
    raw_frame->height = height_;
    raw_frame->stride = stride_;
    raw_frame->seq = ++frame_seq_;
    raw_frame->timestamp_ns =
        static_cast<int64_t>(buf.timestamp.tv_sec) * 1000000000LL +
        static_cast<int64_t>(buf.timestamp.tv_usec) * 1000LL;

    // 关键：自定义删除器通过 weak_ptr 在帧生命周期结束时自动 QBUF 归还给内核
    std::weak_ptr<V4L2Camera> weak_self = shared_from_this();
    return std::shared_ptr<DmaFrame>(raw_frame, [weak_self, idx](DmaFrame* ptr) {
        if (auto self = weak_self.lock()) {
            self->requeue(idx);
        }
        delete ptr;
    });
}

void V4L2Camera::requeue(uint32_t index) {
    std::lock_guard<std::mutex> lock(io_mtx_);
    if (!streaming_ || fd_ < 0 || index >= buffers_.size()) {
        return;
    }

    v4l2_buffer buf{};
    v4l2_plane planes[VIDEO_MAX_PLANES]{};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = index;
    buf.m.planes = planes;
    buf.length = num_planes_;

    if (xioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
        std::cerr << "[V4L2] auto VIDIOC_QBUF[" << index << "] failed: "
                  << std::strerror(errno) << "\n";
    }
}

void V4L2Camera::stop() {
    std::lock_guard<std::mutex> lock(io_mtx_);
    if (streaming_ && fd_ >= 0) {
        v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        xioctl(fd_, VIDIOC_STREAMOFF, &type);
        streaming_ = false;
    }

    for (auto& b : buffers_) {
        if (b.vir_addr && b.vir_addr != MAP_FAILED) {
            ::munmap(b.vir_addr, b.length);
            b.vir_addr = nullptr;
        }
        if (b.dmabuf_fd >= 0) {
            ::close(b.dmabuf_fd);
            b.dmabuf_fd = -1;
        }
    }
    buffers_.clear();

    if (fd_ >= 0) {
        v4l2_requestbuffers req{};
        req.count = 0;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        req.memory = V4L2_MEMORY_MMAP;
        xioctl(fd_, VIDIOC_REQBUFS, &req);

        ::close(fd_);
        fd_ = -1;
    }
}