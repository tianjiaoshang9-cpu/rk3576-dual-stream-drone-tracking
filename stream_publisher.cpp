#include "stream_publisher.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <linux/sockios.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/epoll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

#include <rga/im2d.hpp>
#include <rga/rga.h>

namespace {

constexpr int kHighWatermarkBytes = 32 * 1024; // 32 KB：触发反压，暂停读取编码器
constexpr int kLowWatermarkBytes  = 16 * 1024; // 16 KB：解除反压，恢复流式发送
constexpr int kKernelSndBufBytes  = 64 * 1024; // 64 KB：限制内核发送缓冲防膨胀

bool setNonBlocking(int fd) {
    int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0) return false;
    return (::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0);
}

void tuneLowLatencyTcp(int fd, bool enable_keepalive) {
    int nodelay = 1;
    ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

    int sndbuf = kKernelSndBufBytes;
    ::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

    if (enable_keepalive) {
        int keepalive = 1;
        int idle = 5, intvl = 2, cnt = 3;
        ::setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &keepalive, sizeof(keepalive));
        ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
        ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
        ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
    }
}

int createNonBlockingListener(uint16_t port, bool loopback_only) {
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;

    int reuse = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    if (!setNonBlocking(fd)) {
        ::close(fd);
        return -1;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = loopback_only ? htonl(INADDR_LOOPBACK) : htonl(INADDR_ANY);

    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 ||
        ::listen(fd, 4) < 0) {
        ::close(fd);
        return -1;
    }
    return fd;
}

bool updateEpollEvents(int epfd, int fd, uint32_t events) {
    if (fd < 0) return false;
    epoll_event ev{};
    ev.events = events;
    ev.data.fd = fd;
    return (::epoll_ctl(epfd, EPOLL_CTL_MOD, fd, &ev) == 0);
}

uint16_t parsePortOrDefault(const std::string& url, uint16_t def_port) {
    if (url.empty()) return def_port;
    size_t pos = url.rfind(':');
    if (pos != std::string::npos && pos + 1 < url.size()) {
        int p = std::atoi(url.substr(pos + 1).c_str());
        if (p > 0 && p <= 65535) return static_cast<uint16_t>(p);
    }
    return def_port;
}

} // namespace

StreamPublisher::StreamPublisher(int src_w, int src_h, int half_w, int canvas_h,
                                 int fps, std::string dst_url, uint16_t tcp_port)
    : src_w_(src_w), src_h_(src_h), half_w_(half_w), canvas_h_(canvas_h), fps_(fps),
      tcp_port_(parsePortOrDefault(dst_url, tcp_port)),
      dst_url_(dst_url.empty() ? ("tcp://0.0.0.0:" + std::to_string(tcp_port_)) : std::move(dst_url)) {}

StreamPublisher::~StreamPublisher() {
    stop();
}

void StreamPublisher::updateFrame(int stream_id, std::shared_ptr<PooledFrame> frame) {
    if (stream_id < 0 || stream_id > 1) return;
    std::lock_guard<std::mutex> lock(vis_mtx_[stream_id]);
    latest_vis_[stream_id] = std::move(frame);
}

bool StreamPublisher::start() {
    if (running_.exchange(true)) return true;
    worker_ = std::thread(&StreamPublisher::runLoop, this);
    return true;
}

void StreamPublisher::stop() {
    if (!running_.exchange(false)) return;
    if (worker_.joinable()) worker_.join();
}

TcpNetStats StreamPublisher::getNetStats() const {
    return TcpNetStats{
        ext_client_fd_.load() >= 0,
        last_unsent_bytes_.load(),
        backpressure_cnt_.load(),
        total_sent_bytes_.load() / 1024ULL
    };
}

void StreamPublisher::netProxyLoop(int ext_listen_fd, int int_listen_fd) {
    int epfd = ::epoll_create1(EPOLL_CLOEXEC);
    if (epfd < 0) {
        std::cerr << "[TCP-Gateway] epoll_create1 failed: " << std::strerror(errno) << "\n";
        return;
    }

    auto addListenFd = [&](int lfd) {
        epoll_event ev{};
        ev.events = EPOLLIN;
        ev.data.fd = lfd;
        ::epoll_ctl(epfd, EPOLL_CTL_ADD, lfd, &ev);
    };
    addListenFd(ext_listen_fd);
    addListenFd(int_listen_fd);

    int int_conn_fd = -1;
    bool int_read_enabled = false;
    bool backpressure_active = false;

    std::vector<uint8_t> pending_buf(1316 * 8); // ~10.5 KB 暂存区，处理部分发送与反压残留
    size_t pending_offset = 0;
    size_t pending_size = 0;

    auto closeExtClient = [&](const char* reason) {
        int cli = ext_client_fd_.exchange(-1);
        if (cli >= 0) {
            ::epoll_ctl(epfd, EPOLL_CTL_DEL, cli, nullptr);
            ::close(cli);
            last_unsent_bytes_.store(0);
            pending_offset = 0;
            pending_size = 0;
            backpressure_active = false;
            if (reason) std::cout << "[TCP-Gateway] Client disconnected (" << reason << ")\n";
        }
    };

    auto setEncoderReadPaused = [&](bool pause) {
        if (int_conn_fd < 0) return;
        if (pause && int_read_enabled) {
            updateEpollEvents(epfd, int_conn_fd, EPOLLRDHUP);
            int_read_enabled = false;
        } else if (!pause && !int_read_enabled) {
            updateEpollEvents(epfd, int_conn_fd, EPOLLIN | EPOLLRDHUP);
            int_read_enabled = true;
        }
    };

    auto flushPendingToClient = [&]() {
        int cli = ext_client_fd_.load();
        if (cli < 0) {
            pending_offset = 0;
            pending_size = 0;
            return;
        }

        while (pending_offset < pending_size) {
            int unsent = 0;
            if (::ioctl(cli, TIOCOUTQ, &unsent) == 0) {
                last_unsent_bytes_.store(unsent);
                if (unsent >= kHighWatermarkBytes) {
                    if (!backpressure_active) {
                        backpressure_active = true;
                        backpressure_cnt_.fetch_add(1);
                    }
                    break;
                }
            }

            ssize_t s = ::send(cli, pending_buf.data() + pending_offset,
                               pending_size - pending_offset, MSG_NOSIGNAL);
            if (s > 0) {
                pending_offset += static_cast<size_t>(s);
                total_sent_bytes_.fetch_add(static_cast<uint64_t>(s));
            } else if (s < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                if (!backpressure_active) {
                    backpressure_active = true;
                    backpressure_cnt_.fetch_add(1);
                }
                break;
            } else if (s < 0 && errno == EINTR) {
                continue;
            } else {
                closeExtClient(std::strerror(errno));
                return;
            }
        }

        if (pending_offset >= pending_size) {
            pending_offset = 0;
            pending_size = 0;
        }
    };

    epoll_event events[8];
    while (running_.load()) {
        int cli = ext_client_fd_.load();

        // 1. 每次 epoll 周期刷新 TIOCOUTQ 水位并尝试排空暂存区
        if (cli >= 0) {
            int unsent = 0;
            if (::ioctl(cli, TIOCOUTQ, &unsent) == 0) {
                last_unsent_bytes_.store(unsent);
                if (unsent >= kHighWatermarkBytes) {
                    if (!backpressure_active) {
                        backpressure_active = true;
                        backpressure_cnt_.fetch_add(1);
                    }
                } else if (backpressure_active && unsent <= kLowWatermarkBytes && pending_size == 0) {
                    backpressure_active = false;
                }
            }
            if (pending_offset < pending_size) {
                flushPendingToClient();
            }
        } else {
            backpressure_active = false;
        }

        // 2. 根据反压状态动态开关编码器管道的 EPOLLIN 监听，实现背压传导
        setEncoderReadPaused(backpressure_active || (pending_offset < pending_size));

        int nfds = ::epoll_wait(epfd, events, 8, 5);
        for (int i = 0; i < nfds; ++i) {
            int fd = events[i].data.fd;
            uint32_t ev = events[i].events;

            if (fd == ext_listen_fd) {
                // 接受外部 TCP 播放器连接（新连接抢占旧连接，避免重连冲突）
                while (true) {
                    sockaddr_in cli_addr{};
                    socklen_t len = sizeof(cli_addr);
                    int new_cli = ::accept(ext_listen_fd, reinterpret_cast<sockaddr*>(&cli_addr), &len);
                    if (new_cli < 0) break;

                    setNonBlocking(new_cli);
                    tuneLowLatencyTcp(new_cli, true);
                    closeExtClient("replaced by new viewer");

                    epoll_event cev{};
                    cev.events = EPOLLIN | EPOLLRDHUP | EPOLLHUP | EPOLLERR;
                    cev.data.fd = new_cli;
                    ::epoll_ctl(epfd, EPOLL_CTL_ADD, new_cli, &cev);
                    ext_client_fd_.store(new_cli);

                    char ip_str[INET_ADDRSTRLEN] = {0};
                    ::inet_ntop(AF_INET, &cli_addr.sin_addr, ip_str, sizeof(ip_str));
                    std::cout << "[TCP-Gateway] Viewer connected: " << ip_str
                              << ":" << ntohs(cli_addr.sin_port)
                              << " (NODELAY=1, SNDBUF=64KB, Watermark=32KB)\n";
                }
            } else if (fd == int_listen_fd) {
                // 接受本机 ffmpeg 编码器连接
                while (true) {
                    int new_int = ::accept(int_listen_fd, nullptr, nullptr);
                    if (new_int < 0) break;

                    if (int_conn_fd >= 0) {
                        ::epoll_ctl(epfd, EPOLL_CTL_DEL, int_conn_fd, nullptr);
                        ::close(int_conn_fd);
                    }
                    setNonBlocking(new_int);
                    tuneLowLatencyTcp(new_int, false);
                    int_conn_fd = new_int;
                    int_read_enabled = true;

                    epoll_event iev{};
                    iev.events = EPOLLIN | EPOLLRDHUP;
                    iev.data.fd = int_conn_fd;
                    ::epoll_ctl(epfd, EPOLL_CTL_ADD, int_conn_fd, &iev);
                }
            } else if (fd == ext_client_fd_.load()) {
                // 监控外部客户端断开或异常
                if (ev & (EPOLLRDHUP | EPOLLHUP | EPOLLERR)) {
                    closeExtClient("peer closed");
                } else if (ev & EPOLLIN) {
                    char drain[64];
                    ssize_t r = ::recv(fd, drain, sizeof(drain), 0);
                    if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
                        closeExtClient("EOF");
                    }
                }
            } else if (fd == int_conn_fd) {
                // 从编码器非阻塞读取 MPEG-TS 数据并转发至外部客户端
                if (ev & (EPOLLRDHUP | EPOLLHUP | EPOLLERR)) {
                    ::epoll_ctl(epfd, EPOLL_CTL_DEL, int_conn_fd, nullptr);
                    ::close(int_conn_fd);
                    int_conn_fd = -1;
                    int_read_enabled = false;
                    continue;
                }
                if ((ev & EPOLLIN) && !backpressure_active && pending_offset == pending_size) {
                    ssize_t r = ::recv(int_conn_fd, pending_buf.data(), pending_buf.size(), 0);
                    if (r > 0) {
                        if (ext_client_fd_.load() >= 0) {
                            pending_offset = 0;
                            pending_size = static_cast<size_t>(r);
                            flushPendingToClient();
                        }
                    } else if (r == 0) {
                        ::epoll_ctl(epfd, EPOLL_CTL_DEL, int_conn_fd, nullptr);
                        ::close(int_conn_fd);
                        int_conn_fd = -1;
                        int_read_enabled = false;
                    }
                }
            }
        }
    }

    closeExtClient(nullptr);
    if (int_conn_fd >= 0) ::close(int_conn_fd);
    ::close(epfd);
}

void StreamPublisher::runLoop() {
    const uint16_t int_port = static_cast<uint16_t>(tcp_port_ + 1);
    int ext_listen_fd = createNonBlockingListener(tcp_port_, false);
    int int_listen_fd = createNonBlockingListener(int_port, true);
    if (ext_listen_fd < 0 || int_listen_fd < 0) {
        std::cerr << "[TCP-Gateway] Failed to bind TCP ports " << tcp_port_ << "/" << int_port << "\n";
        if (ext_listen_fd >= 0) ::close(ext_listen_fd);
        if (int_listen_fd >= 0) ::close(int_listen_fd);
        return;
    }

    std::thread proxy_thread(&StreamPublisher::netProxyLoop, this, ext_listen_fd, int_listen_fd);

    const int canvas_w = half_w_ * 2;
    std::vector<uint8_t> nv12_canvas(static_cast<size_t>(canvas_w * canvas_h_ * 3 / 2), 128);
    std::memset(nv12_canvas.data(), 16, static_cast<size_t>(canvas_w * canvas_h_));

    rga_buffer_t dst_nv12 = wrapbuffer_virtualaddr_t(nv12_canvas.data(), canvas_w, canvas_h_,
                                                     canvas_w, canvas_h_, RK_FORMAT_YCbCr_420_SP);
    im_rect src_rect  = {0, 0, src_w_, src_h_};
    im_rect dst_left  = {0, 0, half_w_, canvas_h_};
    im_rect dst_right = {half_w_, 0, half_w_, canvas_h_};
    rga_buffer_t pat{};
    im_rect pat_rect{};

    bool use_mpp = hasCodecFeature("-encoders", "h264_rkmpp");
    std::string enc_args = use_mpp
        ? ("-c:v h264_rkmpp -b:v 2M -g " + std::to_string(fps_))
        : ("-c:v libx264 -preset ultrafast -tune zerolatency -threads 2 -b:v 1500k -g " + std::to_string(fps_));

    std::string push_cmd = "ffmpeg -loglevel error -y -f rawvideo -pix_fmt nv12 -s " +
                           std::to_string(canvas_w) + "x" + std::to_string(canvas_h_) +
                           " -r " + std::to_string(fps_) + " -i - " + enc_args +
                           " -bsf:v dump_extra -f mpegts tcp://127.0.0.1:" + std::to_string(int_port);

    const auto interval = std::chrono::milliseconds(1000 / std::max(1, fps_));
    while (running_.load()) {
        FILE* pipe = popen(push_cmd.c_str(), "w");
        if (!pipe) {
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            continue;
        }
        std::cout << "[Stream] Non-blocking TCP Server ready on 0.0.0.0:" << tcp_port_
                  << " (" << (use_mpp ? "h264_rkmpp HW" : "libx264 SW")
                  << ", " << canvas_w << "x" << canvas_h_ << "@" << fps_ << "fps)\n";

        while (running_.load()) {
            auto t0 = std::chrono::steady_clock::now();

            // 无外部客户端连接时休眠跳过，零 RGA 与编码开销
            if (ext_client_fd_.load() < 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(40));
                continue;
            }

            // 每次循环均直接抓取最新渲染帧，被反压阻塞期间的旧帧已被自动覆盖丢弃
            std::shared_ptr<PooledFrame> f0, f1;
            { std::lock_guard<std::mutex> l0(vis_mtx_[0]); f0 = latest_vis_[0]; }
            { std::lock_guard<std::mutex> l1(vis_mtx_[1]); f1 = latest_vis_[1]; }

            if (f0) {
                rga_buffer_t s0 = wrapbuffer_virtualaddr_t(f0->data(), src_w_, src_h_,
                                                           src_w_, src_h_, RK_FORMAT_RGB_888);
                improcess(s0, dst_nv12, pat, src_rect, dst_left, pat_rect, IM_SYNC);
            }
            if (f1) {
                rga_buffer_t s1 = wrapbuffer_virtualaddr_t(f1->data(), src_w_, src_h_,
                                                           src_w_, src_h_, RK_FORMAT_RGB_888);
                improcess(s1, dst_nv12, pat, src_rect, dst_right, pat_rect, IM_SYNC);
            }

            // 当 TIOCOUTQ >= 32KB 触发反压时，此处 fwrite 自然阻塞实现节流
            if (std::fwrite(nv12_canvas.data(), 1, nv12_canvas.size(), pipe) != nv12_canvas.size()) {
                break;
            }
            std::fflush(pipe);

            auto spent = std::chrono::steady_clock::now() - t0;
            if (spent < interval) std::this_thread::sleep_for(interval - spent);
        }
        pclose(pipe);
    }

    ::close(ext_listen_fd);
    ::close(int_listen_fd);
    if (proxy_thread.joinable()) proxy_thread.join();
}

bool StreamPublisher::probeVideoInfo(const std::string& path, VideoMeta& out_meta) {
    std::string cmd = "ffprobe -v error -select_streams v:0 "
                      "-show_entries stream=codec_name,width,height -of csv=s=,:p=0 \"" + path + "\" 2>/dev/null";
    FILE* p = popen(cmd.c_str(), "r");
    if (!p) return false;
    char buf[128] = {0};
    bool ok = false;
    if (std::fgets(buf, sizeof(buf), p)) {
        char codec[32] = {0};
        int w = 0, h = 0;
        if (std::sscanf(buf, "%31[^,],%d,%d", codec, &w, &h) == 3 && w > 0 && h > 0) {
            out_meta = {w, h, codec};
            ok = true;
        }
    }
    pclose(p);
    return ok;
}

bool StreamPublisher::hasCodecFeature(const std::string& flag, const std::string& name) {
    std::string cmd = "ffmpeg -hide_banner " + flag + " 2>/dev/null | grep -q \"" + name + "\"";
    return (std::system(cmd.c_str()) == 0);
}

std::string StreamPublisher::detectClientIp() {
    const char* ssh_client = std::getenv("SSH_CLIENT");
    if (ssh_client && ssh_client[0] != '\0') {
        std::string s(ssh_client);
        size_t sp = s.find(' ');
        if (sp != std::string::npos && sp > 0) return s.substr(0, sp);
    }
    return "192.168.137.1";
}