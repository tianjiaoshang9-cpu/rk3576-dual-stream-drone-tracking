#pragma once

#include "ring_pool.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

struct VideoMeta {
    int width = 1920;
    int height = 1080;
    std::string codec;
};

struct TcpNetStats {
    bool client_connected = false;
    int unsent_bytes = 0;          // 当前内核 TCP 发送队列积压字节数 (TIOCOUTQ)
    uint64_t backpressure_cnt = 0; // 触发 >=32KB 水位反压的累计次数
    uint64_t total_sent_kb = 0;    // 累计成功发送的 KB 数
};

class StreamPublisher {
public:
    StreamPublisher(int src_w, int src_h, int half_w = 480, int canvas_h = 480,
                    int fps = 20, std::string dst_url = "", uint16_t tcp_port = 12345);
    ~StreamPublisher();

    void updateFrame(int stream_id, std::shared_ptr<PooledFrame> frame);
    bool start();
    void stop();

    TcpNetStats getNetStats() const;

    static bool probeVideoInfo(const std::string& path, VideoMeta& out_meta);
    static bool hasCodecFeature(const std::string& flag, const std::string& name);
    static std::string detectClientIp();

private:
    void runLoop();
    void netProxyLoop(int ext_listen_fd, int int_listen_fd);

    int src_w_;
    int src_h_;
    int half_w_;
    int canvas_h_;
    int fps_;
    uint16_t tcp_port_;
    std::string dst_url_;

    std::mutex vis_mtx_[2];
    std::shared_ptr<PooledFrame> latest_vis_[2];

    std::atomic<bool> running_{false};
    std::atomic<int> ext_client_fd_{-1};
    std::atomic<int> last_unsent_bytes_{0};
    std::atomic<uint64_t> backpressure_cnt_{0};
    std::atomic<uint64_t> total_sent_bytes_{0};

    std::thread worker_;
};