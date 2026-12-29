#include "drone_tracker.hpp"
#include "npu_scheduler.hpp"
#include "osd_drawer.hpp"
#include "ring_pool.hpp"
#include "stream_publisher.hpp"
#include "v4l2_camera.hpp"
#include "yolov8_rknn.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rga/im2d.hpp>
#include <rga/rga.h>

namespace {
std::atomic<bool> g_running{true};
void handleSignal(int) { g_running.store(false); }
} // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, handleSignal);
    std::signal(SIGPIPE, SIG_IGN);

    const std::string model_path = (argc > 1) ? argv[1] : "../model/drone_int8.rknn";
    const std::string device     = (argc > 2) ? argv[2] : "/dev/video11";
    const std::string video_path = (argc > 3) ? argv[3] : "../model/drone_test.mp4";
    const std::string stream_dst = (argc > 4) ? argv[4] : "";

    // 1. 优先初始化双核 NPU 推理上下文（供后续创建共享 DMA 内存池）
    const rknn_core_mask cores[2] = {RKNN_NPU_CORE_0, RKNN_NPU_CORE_1};
    Yolov8Rknn detectors[2];
    for (int wid = 0; wid < 2; ++wid) {
        if (!detectors[wid].init(model_path, cores[wid])) return 1;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    auto cam = V4L2Camera::create(device, 1920, 1080, 6);
    if (!cam->start()) return 1;

    constexpr int kModelW = 640, kModelH = 640;
    const size_t kFrameBytes = std::max<size_t>(kModelW * kModelH * 3, detectors[0].inputBytes());
    const int src_w = static_cast<int>(cam->width());
    const int src_h = static_cast<int>(cam->height());
    const float scale0 = std::min(static_cast<float>(kModelW) / src_w, static_cast<float>(kModelH) / src_h);
    const int new_w0 = static_cast<int>(std::lround(src_w * scale0)) & ~1;
    const int new_h0 = static_cast<int>(std::lround(src_h * scale0)) & ~1;
    const int pad_x0 = ((kModelW - new_w0) / 2) & ~1;
    const int pad_y0 = ((kModelH - new_h0) / 2) & ~1;
    LetterboxInfo lb0{src_w, src_h, scale0, pad_x0, pad_y0};

    // 2. 创建 RKNN 驱动级共享 DMA 环形内存池
    FrameRingPool rgb_pool(14, kFrameBytes, detectors[0].context(), detectors[1].context());
    GlobalNpuScheduler scheduler;
    StreamPublisher publisher(kModelW, kModelH, 480, 480, 20, stream_dst);
    publisher.updateFrame(0, rgb_pool.acquire());
    publisher.updateFrame(1, rgb_pool.acquire());
    publisher.start();

    std::atomic<uint64_t> inferred_cnt[2]{{0}, {0}};
    std::atomic<uint64_t> npu_us_total{0}, e2e_us_total{0};
    DroneTracker trackers[2];
    std::mutex tracker_mtx[2];
    std::vector<TrackedObject> latest_tracks[2];

    // 3. 实体摄像头线程：V4L2 DMA-BUF -> RGA 硬件填充 + 缩放直写 RKNN DMA fd
    std::thread cam0_thread([&] {
        im_rect full_rect = {0, 0, kModelW, kModelH};
        im_rect s_rect    = {0, 0, src_w, src_h};
        im_rect d_rect    = {pad_x0, pad_y0, new_w0, new_h0};
        im_rect p_rect{};
        rga_buffer_t pat{};
        uint64_t seq = 0;

        while (g_running.load()) {
            auto frame = cam->dequeue(200);
            if (!frame) continue;
            auto t_cap = std::chrono::steady_clock::now();
            auto buf = rgb_pool.acquire();
            if (!buf) continue;

            rga_buffer_t src = wrapbuffer_fd_t(frame->dmabuf_fd, static_cast<int>(frame->width),
                                               static_cast<int>(frame->height), static_cast<int>(frame->stride),
                                               static_cast<int>(frame->height), RK_FORMAT_YCbCr_420_SP);
            rga_buffer_t dst = wrapbuffer_fd_t(buf->fd(), kModelW, kModelH,
                                               kModelW, kModelH, RK_FORMAT_RGB_888);

            // 使用 RGA 硬件填充 114 灰边，不产生 CPU Cache 脏页
            imfill(dst, full_rect, 0x727272, IM_SYNC);
            if (improcess(src, dst, pat, s_rect, d_rect, p_rect, IM_SYNC) != IM_STATUS_SUCCESS) continue;

            scheduler.submit(0, std::make_shared<InferPacket>(
                InferPacket{0, ++seq, std::move(buf), lb0, t_cap}));
        }
    });

    // 4. 本地模拟视频流线程
    std::thread vid1_thread([&] {
        if (!std::ifstream(video_path, std::ios::binary).good()) {
            std::cerr << "[Vid1] Warning: " << video_path << " not found.\n";
            return;
        }
        VideoMeta meta;
        StreamPublisher::probeVideoInfo(video_path, meta);
        float vscale = std::min(static_cast<float>(kModelW) / meta.width, static_cast<float>(kModelH) / meta.height);
        LetterboxInfo lb1{meta.width, meta.height, vscale,
                          (kModelW - static_cast<int>(std::lround(meta.width * vscale))) / 2,
                          (kModelH - static_cast<int>(std::lround(meta.height * vscale))) / 2};

        std::string dec_opt;
        if (meta.codec == "h264" && StreamPublisher::hasCodecFeature("-decoders", "h264_rkmpp"))
            dec_opt = "-c:v h264_rkmpp ";
        else if ((meta.codec == "hevc" || meta.codec == "h265") && StreamPublisher::hasCodecFeature("-decoders", "hevc_rkmpp"))
            dec_opt = "-c:v hevc_rkmpp ";

        std::string cmd = "ffmpeg -loglevel error -re -stream_loop -1 " + dec_opt +
                          "-threads 2 -i \"" + video_path + "\" "
                          "-vf \"scale=640:640:force_original_aspect_ratio=decrease,"
                          "pad=640:640:(ow-iw)/2:(oh-ih)/2:color=0x727272\" -f rawvideo -pix_fmt rgb24 -";
        FILE* pipe = popen(cmd.c_str(), "r");
        if (!pipe) return;
        std::cout << "[Vid1] Streaming " << video_path << " (" << meta.width << "x" << meta.height << ")\n";

        constexpr size_t kRgbBytes = kModelW * kModelH * 3;
        uint64_t seq = 0;
        while (g_running.load()) {
            auto buf = rgb_pool.acquire();
            if (!buf) { std::this_thread::sleep_for(std::chrono::milliseconds(5)); continue; }
            auto t_cap = std::chrono::steady_clock::now();
            if (std::fread(buf->data(), 1, kRgbBytes, pipe) != kRgbBytes) break;
            scheduler.submit(1, std::make_shared<InferPacket>(
                InferPacket{1, ++seq, std::move(buf), lb1, t_cap}));
        }
        pclose(pipe);
    });

    // 5. 双核 NPU 零拷贝推理与跟踪线程
    std::vector<std::thread> workers;
    for (int wid = 0; wid < 2; ++wid) {
        workers.emplace_back([&, wid] {
            std::vector<Detection> dets;
            while (g_running.load()) {
                auto pkt = scheduler.fetchNext();
                if (!pkt) break;

                double npu_ms = 0.0, post_ms = 0.0;
                const float conf = (pkt->stream_id == 0) ? 0.52f : 0.60f;
                if (!detectors[wid].infer(wid, *pkt->frame, pkt->lb, dets, conf, 0.45f, &npu_ms, &post_ms)) {
                    continue;
                }

                const float max_area = static_cast<float>(pkt->lb.src_w * pkt->lb.src_h) * 0.35f;
                dets.erase(std::remove_if(dets.begin(), dets.end(), [max_area](const Detection& d) {
                    return ((d.x2 - d.x1) * (d.y2 - d.y1)) > max_area;
                }), dets.end());

                npu_us_total.fetch_add(static_cast<uint64_t>(npu_ms * 1000.0));
                ++inferred_cnt[pkt->stream_id];

                int sid = pkt->stream_id;
                std::vector<TrackedObject> tracked;
                {
                    std::lock_guard<std::mutex> lock(tracker_mtx[sid]);
                    tracked = trackers[sid].update(dets);
                    latest_tracks[sid] = tracked;
                }

                osd::drawTracksAndBadge(pkt->frame->data(), kModelW, kModelH, tracked,
                                        (sid == 0) ? "CAM0 LIVE" : "VID1 SIM");
                auto e2e = std::chrono::duration_cast<std::chrono::microseconds>(
                               std::chrono::steady_clock::now() - pkt->t_capture).count();
                e2e_us_total.fetch_add(static_cast<uint64_t>(e2e));
                publisher.updateFrame(sid, pkt->frame);
            }
        });
    }

    // 6. 主循环遥测统计
    auto t0 = std::chrono::steady_clock::now();
    while (g_running.load()) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        uint64_t inf0 = inferred_cnt[0].load(), inf1 = inferred_cnt[1].load(), inf_all = inf0 + inf1;
        double avg_npu = inf_all > 0 ? (static_cast<double>(npu_us_total.load()) / inf_all / 1000.0) : 0.0;
        double avg_e2e = inf_all > 0 ? (static_cast<double>(e2e_us_total.load()) / inf_all / 1000.0) : 0.0;

        std::vector<TrackedObject> snap0, snap1;
        { std::lock_guard<std::mutex> l(tracker_mtx[0]); snap0 = latest_tracks[0]; }
        { std::lock_guard<std::mutex> l(tracker_mtx[1]); snap1 = latest_tracks[1]; }

        std::cout << std::fixed << std::setprecision(1)
                  << "[Stats] Cam0=" << inf0 / elapsed << "fps | Vid1=" << inf1 / elapsed << "fps"
                  << " | NPU_2Core_avg=" << avg_npu << "ms | E2E=" << avg_e2e << "ms"
                  << " | PoolFree=" << rgb_pool.freeCount() << "/14"
                  << " | Tracks(Cam0=" << snap0.size() << ", Vid1=" << snap1.size() << ")\n";
        for (const auto& t : snap0)
            std::cout << "   [Cam0] #" << t.track_id << " " << t.label << " (" << std::setprecision(2) << t.score << ")\n";
        for (const auto& t : snap1)
            std::cout << "   [Vid1] #" << t.track_id << " " << t.label << " (" << std::setprecision(2) << t.score << ")\n";
    }

    scheduler.stop();
    if (cam0_thread.joinable()) cam0_thread.join();
    if (vid1_thread.joinable()) vid1_thread.join();
    for (auto& w : workers) if (w.joinable()) w.join();
    publisher.stop();
    cam->stop();
    std::cout << "Clean exit.\n";
    return 0;
}