#include "vio/udp.h"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace vio {

namespace {

bool resolve(const std::string& host, int port, sockaddr_in& a, std::string& err) {
    std::memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    if (port <= 0 || port > 65535) {
        err = "UDP port out of range: " + std::to_string(port);
        return false;
    }
    a.sin_port = htons(static_cast<uint16_t>(port));
    const std::string h = host == "localhost" ? "127.0.0.1" : host;
    if (inet_pton(AF_INET, h.c_str(), &a.sin_addr) != 1) {
        err = "not an IPv4 address: " + host;
        return false;
    }
    return true;
}

}  // namespace

UdpSender::~UdpSender() { close(); }

bool UdpSender::open(const std::string& host, int port) {
    close();
    sockaddr_in a;
    if (!resolve(host, port, a, error_)) return false;
    loopback_ = (ntohl(a.sin_addr.s_addr) >> 24) == 127;
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
        error_ = std::string("socket: ") + std::strerror(errno);
        return false;
    }
    // connect(): a fixed destination, and the kernel reports a missing receiver (ECONNREFUSED).
    if (::connect(fd_, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) {
        error_ = std::string("connect: ") + std::strerror(errno);
        close();
        return false;
    }
    return true;
}

bool UdpSender::send(const std::vector<uint8_t>& bytes) {
    if (fd_ < 0) return false;
    const ssize_t n = ::send(fd_, bytes.data(), bytes.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
    if (n == static_cast<ssize_t>(bytes.size())) {
        ++sent_;
        return true;
    }
    ++failed_;
    if (n < 0 && errno == ECONNREFUSED) ++refused_;
    if (n < 0) error_ = std::string("send: ") + std::strerror(errno);
    return false;
}

void UdpSender::close() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
}

UdpReceiver::~UdpReceiver() { close(); }

bool UdpReceiver::open(int port, const std::string& host) {
    close();
    sockaddr_in a;
    if (!resolve(host, port == 0 ? 1 : port, a, error_)) return false;
    if (port == 0) a.sin_port = 0;
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0 || ::bind(fd_, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) {
        error_ = std::string("bind: ") + std::strerror(errno);
        close();
        return false;
    }
    socklen_t len = sizeof(a);
    ::getsockname(fd_, reinterpret_cast<sockaddr*>(&a), &len);
    port_ = ntohs(a.sin_port);
    return true;
}

std::vector<uint8_t> UdpReceiver::receive(int timeout_ms) {
    std::vector<uint8_t> buf;
    if (fd_ < 0) return buf;
    pollfd p{fd_, POLLIN, 0};
    if (::poll(&p, 1, timeout_ms) <= 0) return buf;
    buf.resize(65536);
    const ssize_t n = ::recv(fd_, buf.data(), buf.size(), 0);
    buf.resize(n > 0 ? static_cast<size_t>(n) : 0);
    return buf;
}

void UdpReceiver::close() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
}

bool parse_mavlink2(const std::vector<uint8_t>& b, uint8_t crc_extra, Mavlink2Frame& out) {
    if (b.size() < 12 || b[0] != 0xFD) return false;
    const size_t len = b[1];
    const bool signed_frame = b[2] & 1;
    if (b.size() != 10 + len + 2 + (signed_frame ? 13 : 0)) return false;
    uint16_t crc = mavlink_crc(b.data() + 1, 9 + len);
    crc = mavlink_crc(&crc_extra, 1, crc);
    if ((crc & 0xff) != b[10 + len] || (crc >> 8) != b[11 + len]) return false;
    out.seq = b[4];
    out.sysid = b[5];
    out.compid = b[6];
    out.msgid = b[7] | (b[8] << 8) | (static_cast<uint32_t>(b[9]) << 16);
    out.payload.assign(b.begin() + 10, b.begin() + 10 + static_cast<long>(len));
    return true;
}

bool decode_odometry(const Mavlink2Frame& f, DecodedOdometry& o) {
    if (f.msgid != kMavOdometryId || f.payload.size() > 233) return false;
    std::vector<uint8_t> p = f.payload;
    p.resize(233, 0);  // MAVLink 2 cut trailing zeros
    size_t at = 0;
    auto rd = [&](void* dst, size_t n) {
        std::memcpy(dst, p.data() + at, n);
        at += n;
    };
    rd(&o.time_usec, 8);
    rd(&o.x, 4), rd(&o.y, 4), rd(&o.z, 4);
    rd(o.q, 16);
    rd(&o.vx, 4), rd(&o.vy, 4), rd(&o.vz, 4);
    rd(o.rates, 12);
    rd(o.pose_covariance, 84);
    rd(o.velocity_covariance, 84);
    rd(&o.frame_id, 1), rd(&o.child_frame_id, 1), rd(&o.reset_counter, 1), rd(&o.estimator_type, 1);
    rd(&o.quality, 1);
    return true;
}

bool OdometryPublisher::open(const PublisherConfig& cfg, std::string& error) {
    close();
    cfg_ = cfg;
    st_ = PublisherStats{};
    if (!cfg.udp_host.empty()) {
        if (!udp_.open(cfg.udp_host, cfg.udp_port)) {
            error = udp_.error();
            return false;
        }
        if (!udp_.loopback() && !cfg.allow_remote) {
            error = "UDP destination " + cfg.udp_host +
                    " is not a loopback address; sending to another machine needs --udp-allow-remote";
            udp_.close();
            return false;
        }
    }
    if (!cfg.file.empty()) {
        file_.open(cfg.file, std::ios::binary);
        if (!file_) {
            error = "cannot write " + cfg.file;
            udp_.close();
            return false;
        }
    }
    return true;
}

bool OdometryPublisher::publish(const OdometryMessage& m) {
    if (!active()) return false;
    // Never out of order or repeated: ArduPilot's jitter correction and fusion expect increasing
    // times, and an old estimate must never go out with a new stamp.
    if (have_last_ && m.time_usec <= last_t_) {
        ++st_.dropped_not_newer;
        return false;
    }
    const auto now = std::chrono::steady_clock::now();
    if (have_last_) {
        st_.max_gap_s = std::max(st_.max_gap_s, (m.time_usec - last_t_) * 1e-6);
        st_.max_wall_gap_s = std::max(st_.max_wall_gap_s, std::chrono::duration<double>(now - last_wall_).count());
    } else {
        st_.first_t = m.time_usec * 1e-6;
    }
    have_last_ = true;
    last_t_ = m.time_usec;
    last_wall_ = now;
    st_.last_t = m.time_usec * 1e-6;
    ++st_.built;
    st_.invalid += m.quality < 0;
    const auto frame = mavlink2_frame(kMavOdometryId, kMavOdometryCrcExtra, pack_odometry_payload(m), seq_++,
                                      cfg_.sysid, cfg_.compid);
    if (udp_.is_open()) {
        udp_.send(frame);
        st_.udp_sent = udp_.sent();
        st_.udp_failed = udp_.failed();
        st_.udp_refused = udp_.refused();
    }
    if (file_.is_open()) {
        file_.write(reinterpret_cast<const char*>(frame.data()), static_cast<std::streamsize>(frame.size()));
        st_.file_written += static_cast<bool>(file_);
    }
    return true;
}

void OdometryPublisher::close() {
    udp_.close();
    if (file_.is_open()) file_.close();
}

}  // namespace vio
