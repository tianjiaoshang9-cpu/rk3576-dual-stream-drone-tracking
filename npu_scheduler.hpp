#pragma once

#include "ring_pool.hpp"
#include "yolov8_rknn.hpp"
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>

struct InferPacket {
    int stream_id = 0;
    uint64_t frame_seq = 0;
    std::shared_ptr<PooledFrame> frame;
    LetterboxInfo lb;
    std::chrono::steady_clock::time_point t_capture;
};

class GlobalNpuScheduler {
public:
    static constexpr int kNumStreams = 2;

    bool submit(int stream_id, std::shared_ptr<InferPacket> pkt) {
        if (stream_id < 0 || stream_id >= kNumStreams) return false;
        bool replaced_old = false;
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (stopped_) return false;
            replaced_old = (slots_[stream_id] != nullptr);
            slots_[stream_id] = std::move(pkt);
        }
        cv_.notify_one();
        return replaced_old;
    }

    std::shared_ptr<InferPacket> fetchNext() {
        std::unique_lock<std::mutex> lock(mtx_);
        cv_.wait(lock, [this] {
            return stopped_ || slots_[0] != nullptr || slots_[1] != nullptr;
        });
        if (stopped_ && slots_[0] == nullptr && slots_[1] == nullptr) {
            return nullptr;
        }
        for (int offset = 0; offset < kNumStreams; ++offset) {
            int sid = (rr_cursor_ + offset) % kNumStreams;
            if (slots_[sid] != nullptr) {
                rr_cursor_ = (sid + 1) % kNumStreams;
                return std::move(slots_[sid]);
            }
        }
        return nullptr;
    }

    void stop() {
        {
            std::lock_guard<std::mutex> lock(mtx_);
            stopped_ = true;
            for (int i = 0; i < kNumStreams; ++i) slots_[i].reset();
        }
        cv_.notify_all();
    }

private:
    std::mutex mtx_;
    std::condition_variable cv_;
    std::shared_ptr<InferPacket> slots_[kNumStreams];
    int rr_cursor_ = 0;
    bool stopped_ = false;
};
