#pragma once

#include "rknn_api.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <memory>
#include <mutex>
#include <vector>

struct PooledFrame {
    size_t slot_idx = 0;
    rknn_tensor_mem* mem[2] = {nullptr, nullptr}; // [0]: Core0 映射, [1]: Core1 映射

    uint8_t* data() { return static_cast<uint8_t*>(mem[0]->virt_addr); }
    const uint8_t* data() const { return static_cast<const uint8_t*>(mem[0]->virt_addr); }
    int fd() const { return mem[0]->fd; }
    size_t bytes() const { return mem[0]->size; }
};

class FrameRingPool {
public:
    FrameRingPool(size_t pool_size, size_t frame_bytes, rknn_context ctx0, rknn_context ctx1)
        : ctx0_(ctx0), ctx1_(ctx1), slots_(pool_size), alive_(std::make_shared<std::atomic<bool>>(true)) {
        for (size_t i = 0; i < pool_size; ++i) {
            slots_[i].slot_idx = i;
            slots_[i].mem[0] = rknn_create_mem(ctx0_, static_cast<uint32_t>(frame_bytes));
            if (!slots_[i].mem[0]) {
                std::cerr << "[DmaPool] rknn_create_mem failed at slot " << i << "\n";
                continue;
            }
            slots_[i].mem[1] = rknn_create_mem_from_fd(
                ctx1_, slots_[i].mem[0]->fd, slots_[i].mem[0]->virt_addr,
                slots_[i].mem[0]->size, 0);
            if (!slots_[i].mem[1]) {
                std::cerr << "[DmaPool] rknn_create_mem_from_fd failed at slot " << i << "\n";
                rknn_destroy_mem(ctx0_, slots_[i].mem[0]);
                slots_[i].mem[0] = nullptr;
                continue;
            }
            free_indices_.push_back(i);
        }
    }

    ~FrameRingPool() {
        alive_->store(false);
        for (auto& s : slots_) {
            if (s.mem[1]) rknn_destroy_mem(ctx1_, s.mem[1]);
            if (s.mem[0]) rknn_destroy_mem(ctx0_, s.mem[0]);
        }
    }

    std::shared_ptr<PooledFrame> acquire() {
        size_t idx = 0;
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (free_indices_.empty()) return nullptr;
            idx = free_indices_.back();
            free_indices_.pop_back();
        }

        auto alive_flag = alive_;
        return std::shared_ptr<PooledFrame>(&slots_[idx], [this, alive_flag](PooledFrame* p) {
            if (alive_flag->load()) {
                std::lock_guard<std::mutex> lock(mtx_);
                free_indices_.push_back(p->slot_idx);
            }
        });
    }

    size_t freeCount() const {
        std::lock_guard<std::mutex> lock(mtx_);
        return free_indices_.size();
    }

private:
    rknn_context ctx0_;
    rknn_context ctx1_;
    std::vector<PooledFrame> slots_;
    mutable std::mutex mtx_;
    std::vector<size_t> free_indices_;
    std::shared_ptr<std::atomic<bool>> alive_;
};