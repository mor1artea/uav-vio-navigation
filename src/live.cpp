#include "vio/live.h"

#include <opencv2/imgcodecs.hpp>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>

namespace vio {

// ---------------------------------------------------------------- bus

int SensorBus::lane(SensorMessage::Kind k) {
    switch (k) {
        case SensorMessage::IMU: return 0;
        case SensorMessage::FRAME: return 1;
        default: return 2;
    }
}

bool SensorBus::push(SensorMessage m) {
    const int l = lane(m.kind);
    const size_t cap = l == 0 ? cfg_.imu_capacity : l == 1 ? cfg_.frame_capacity : cfg_.aux_capacity;
    // End markers are never dropped: without them the pipeline would wait for the stream forever.
    const bool end = m.kind >= SensorMessage::END_IMU;
    std::unique_lock<std::mutex> lk(mu_);
    if (closed_) return false;
    if (q_[l].size() >= cap && !end) {
        if (cfg_.overflow == Overflow::DROP) {
            ++st_.dropped[l];
            return false;
        }
        cv_push_.wait(lk, [&] { return closed_ || q_[l].size() < cap; });
        if (closed_) return false;
    }
    m.arrival = std::chrono::steady_clock::now();
    m.order = next_order_++;
    q_[l].push_back(std::move(m));
    ++st_.pushed[l];
    st_.high_water[l] = std::max(st_.high_water[l], q_[l].size());
    cv_pop_.notify_one();
    return true;
}

bool SensorBus::pop(SensorMessage& out, std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lk(mu_);
    auto any = [&] { return !q_[0].empty() || !q_[1].empty() || !q_[2].empty(); };
    if (!cv_pop_.wait_for(lk, timeout, [&] { return any() || closed_; })) return false;
    if (!any()) return false;  // closed and empty
    int best = -1;
    for (int l = 0; l < 3; ++l)
        if (!q_[l].empty() && (best < 0 || q_[l].front().order < q_[best].front().order)) best = l;
    out = std::move(q_[best].front());
    q_[best].pop_front();
    cv_push_.notify_all();
    return true;
}

void SensorBus::close() {
    std::lock_guard<std::mutex> lk(mu_);
    closed_ = true;
    cv_push_.notify_all();
    cv_pop_.notify_all();
}

bool SensorBus::closed() const {
    std::lock_guard<std::mutex> lk(mu_);
    return closed_;
}

BusStats SensorBus::stats() const {
    std::lock_guard<std::mutex> lk(mu_);
    return st_;
}

// ---------------------------------------------------------------- session sources

bool PaceClock::wait(Timestamp t, const std::atomic<bool>& stop) const {
    if (speed <= 0) return !stop;
    const auto due = start + std::chrono::nanoseconds(static_cast<long long>((t - t0) / speed));
    while (!stop) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= due) return true;
        std::this_thread::sleep_for(std::min<std::chrono::steady_clock::duration>(due - now, std::chrono::milliseconds(20)));
    }
    return false;
}

void SessionImuSource::run(SensorBus& bus, const std::atomic<bool>& stop) {
    size_t i = 0, ib = 0, il = 0;
    constexpr Timestamp kEnd = std::numeric_limits<Timestamp>::max();
    while (!stop && (i < s_.imu.size() || ib < s_.baro.size() || il < s_.landed.size())) {
        const Timestamp ti = i < s_.imu.size() ? s_.imu[i].t : kEnd;
        const Timestamp tb = ib < s_.baro.size() ? s_.baro[ib].first : kEnd;
        const Timestamp tl = il < s_.landed.size() ? s_.landed[il].first : kEnd;
        const Timestamp t = std::min({ti, tb, tl});
        if (!clock_.wait(t, stop)) break;
        SensorMessage m;
        if (t == ti) {
            m.kind = SensorMessage::IMU;
            m.imu = s_.imu[i++];
        } else if (t == tb) {
            m.kind = SensorMessage::BARO;
            m.t = s_.baro[ib].first;
            m.value = s_.baro[ib++].second;
        } else {
            m.kind = SensorMessage::LANDED;
            m.t = s_.landed[il].first;
            m.ivalue = s_.landed[il++].second;
        }
        bus.push(std::move(m));
    }
    for (auto k : {SensorMessage::END_IMU, SensorMessage::END_BARO, SensorMessage::END_LANDED}) {
        SensorMessage e;
        e.kind = k;
        bus.push(std::move(e));
    }
}

void SessionCameraSource::run(SensorBus& bus, const std::atomic<bool>& stop) {
    const auto lat = static_cast<Timestamp>(latency_ms_ * 1e6);
    for (size_t k = 0; k < s_.frames.size() && !stop; ++k) {
        if (!clock_.wait(s_.frames[k].t + lat, stop)) break;
        SensorMessage m;
        m.kind = SensorMessage::FRAME;
        m.frame.frame = s_.frames[k];
        // Decode here, in the camera thread, as a camera driver would deliver a ready image.
        if (load_images_ && !m.frame.frame.image_path.empty())
            m.frame.image = cv::imread(m.frame.frame.image_path, cv::IMREAD_GRAYSCALE);
        bus.push(std::move(m));
    }
    SensorMessage e;
    e.kind = SensorMessage::END_CAMERA;
    bus.push(std::move(e));
}

// ---------------------------------------------------------------- VS protocol

namespace {

constexpr uint8_t kImu = 1, kImage = 2, kBaro = 3, kLanded = 4, kEnd = 5, kFeatures = 6, kRef = 7, kStreams = 8;

template <class T>
void put(std::vector<uint8_t>& b, T v) {
    uint8_t raw[sizeof(T)];
    std::memcpy(raw, &v, sizeof(T));
    b.insert(b.end(), raw, raw + sizeof(T));
}

std::vector<uint8_t> record(uint8_t type, const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> b = {'V', 'S', type, 0};
    put<uint32_t>(b, static_cast<uint32_t>(payload.size()));
    b.insert(b.end(), payload.begin(), payload.end());
    return b;
}

template <class T>
T get(const uint8_t*& p) {
    T v;
    std::memcpy(&v, p, sizeof(T));
    p += sizeof(T);
    return v;
}

}  // namespace

std::vector<uint8_t> encode_imu(const ImuSample& m) {
    std::vector<uint8_t> p;
    put<int64_t>(p, m.t);
    for (int i = 0; i < 3; ++i) put<double>(p, m.gyro(i));
    for (int i = 0; i < 3; ++i) put<double>(p, m.accel(i));
    return record(kImu, p);
}

std::vector<uint8_t> encode_features(const CameraFrame& f) {
    std::vector<uint8_t> p;
    put<int64_t>(p, f.t);
    put<int32_t>(p, static_cast<int32_t>(f.features.size()));
    for (const auto& o : f.features) {
        put<int64_t>(p, o.id);
        put<double>(p, o.uv.x());
        put<double>(p, o.uv.y());
    }
    return record(kFeatures, p);
}

std::vector<uint8_t> encode_image(Timestamp t, const cv::Mat& grey) {
    std::vector<uint8_t> p;
    put<int64_t>(p, t);
    put<int32_t>(p, grey.cols);
    put<int32_t>(p, grey.rows);
    for (int r = 0; r < grey.rows; ++r) p.insert(p.end(), grey.ptr<uint8_t>(r), grey.ptr<uint8_t>(r) + grey.cols);
    return record(kImage, p);
}

std::vector<uint8_t> encode_baro(Timestamp t, double alt) {
    std::vector<uint8_t> p;
    put<int64_t>(p, t);
    put<double>(p, alt);
    return record(kBaro, p);
}

std::vector<uint8_t> encode_landed(Timestamp t, int state) {
    std::vector<uint8_t> p;
    put<int64_t>(p, t);
    put<int32_t>(p, state);
    return record(kLanded, p);
}

std::vector<uint8_t> encode_reference(const State& s) {
    std::vector<uint8_t> p;
    put<int64_t>(p, s.t);
    for (int i = 0; i < 3; ++i) put<double>(p, s.p(i));
    put<double>(p, s.q.w()), put<double>(p, s.q.x()), put<double>(p, s.q.y()), put<double>(p, s.q.z());
    for (int i = 0; i < 3; ++i) put<double>(p, s.v(i));
    for (int i = 0; i < 3; ++i) put<double>(p, s.bg(i));
    for (int i = 0; i < 3; ++i) put<double>(p, s.ba(i));
    return record(kRef, p);
}

std::vector<uint8_t> encode_end() { return record(kEnd, {}); }

std::vector<uint8_t> encode_streams(bool imu, bool camera, bool baro, bool landed) {
    return record(kStreams, {static_cast<uint8_t>((imu ? 1 : 0) | (camera ? 2 : 0) | (baro ? 4 : 0) | (landed ? 8 : 0))});
}

bool StreamDecoder::feed(const uint8_t* data, size_t n, std::vector<SensorMessage>& out) {
    buf_.insert(buf_.end(), data, data + n);
    size_t at = 0;
    while (buf_.size() - at >= 8) {
        const uint8_t* h = buf_.data() + at;
        if (h[0] != 'V' || h[1] != 'S') {
            error_ = "bad record magic";
            return false;
        }
        uint32_t len;
        std::memcpy(&len, h + 4, 4);
        if (len > 64u * 1024 * 1024) {
            error_ = "record too long: " + std::to_string(len);
            return false;
        }
        if (buf_.size() - at < 8 + len) break;
        const uint8_t type = h[2];
        const uint8_t* p = h + 8;
        auto need = [&](size_t bytes) {
            if (len == bytes) return true;
            error_ = "record type " + std::to_string(type) + ": length " + std::to_string(len) + ", expected " + std::to_string(bytes);
            return false;
        };
        SensorMessage m;
        switch (type) {
            case kImu:
                if (!need(56)) return false;
                m.kind = SensorMessage::IMU;
                m.imu.t = get<int64_t>(p);
                for (int i = 0; i < 3; ++i) m.imu.gyro(i) = get<double>(p);
                for (int i = 0; i < 3; ++i) m.imu.accel(i) = get<double>(p);
                break;
            case kImage: {
                if (len < 16) return need(16);
                m.kind = SensorMessage::FRAME;
                m.frame.frame.t = get<int64_t>(p);
                const int w = get<int32_t>(p), hgt = get<int32_t>(p);
                if (w <= 0 || hgt <= 0 || !need(16 + static_cast<size_t>(w) * hgt)) {
                    if (error_.empty()) error_ = "bad image size";
                    return false;
                }
                m.frame.image = cv::Mat(hgt, w, CV_8UC1);
                std::memcpy(m.frame.image.data, p, static_cast<size_t>(w) * hgt);
                break;
            }
            case kBaro:
                if (!need(16)) return false;
                m.kind = SensorMessage::BARO;
                m.t = get<int64_t>(p);
                m.value = get<double>(p);
                break;
            case kLanded:
                if (!need(12)) return false;
                m.kind = SensorMessage::LANDED;
                m.t = get<int64_t>(p);
                m.ivalue = get<int32_t>(p);
                break;
            case kFeatures: {
                if (len < 12) return need(12);
                m.kind = SensorMessage::FRAME;
                m.frame.frame.t = get<int64_t>(p);
                const int32_t k = get<int32_t>(p);
                if (k < 0 || !need(12 + static_cast<size_t>(k) * 24)) {
                    if (error_.empty()) error_ = "bad feature count";
                    return false;
                }
                for (int i = 0; i < k; ++i) {
                    FeatureObs o;
                    o.id = get<int64_t>(p);
                    o.uv.x() = get<double>(p);
                    o.uv.y() = get<double>(p);
                    m.frame.frame.features.push_back(o);
                }
                break;
            }
            case kRef: {
                if (len != 88 && len != 136) return need(88);
                m.kind = SensorMessage::REFERENCE;
                m.ref.t = get<int64_t>(p);
                for (int i = 0; i < 3; ++i) m.ref.p(i) = get<double>(p);
                const double w = get<double>(p), x = get<double>(p), y = get<double>(p), z = get<double>(p);
                // Normalized as the session loader does; a reference without a usable attitude is dropped.
                const Eigen::Quaterniond q(w, x, y, z);
                if (!q.coeffs().allFinite() || q.norm() < 0.5) {
                    at += 8 + len;
                    continue;
                }
                m.ref.q = q.normalized();
                for (int i = 0; i < 3; ++i) m.ref.v(i) = get<double>(p);
                if (len == 136) {
                    for (int i = 0; i < 3; ++i) m.ref.bg(i) = get<double>(p);
                    for (int i = 0; i < 3; ++i) m.ref.ba(i) = get<double>(p);
                }
                m.t = m.ref.t;
                break;
            }
            case kStreams: {
                // The streams this sender carries; the others end now (nothing waits for them).
                if (!need(1)) return false;
                const uint8_t bits = *p;
                const SensorMessage::Kind ends[4] = {SensorMessage::END_IMU, SensorMessage::END_CAMERA,
                                                     SensorMessage::END_BARO, SensorMessage::END_LANDED};
                for (int i = 0; i < 4; ++i)
                    if (!(bits & (1u << i))) {
                        SensorMessage e;
                        e.kind = ends[i];
                        out.push_back(std::move(e));
                    }
                at += 8 + len;
                continue;
            }
            case kEnd:
                if (!need(0)) return false;
                ended_ = true;
                at += 8;
                buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(at));
                return true;
            default:
                error_ = "unknown record type " + std::to_string(type);
                return false;
        }
        out.push_back(std::move(m));
        at += 8 + len;
    }
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(at));
    return true;
}

StreamSource::~StreamSource() {
    if (listen_fd_ >= 0) ::close(listen_fd_);
}

bool StreamSource::listen(std::string& error) {
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) {
        error = std::string("socket: ") + std::strerror(errno);
        return false;
    }
    const int one = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<uint16_t>(port_));
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  // loopback only
    if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0 || ::listen(listen_fd_, 1) != 0) {
        error = std::string("bind/listen on 127.0.0.1:") + std::to_string(port_) + ": " + std::strerror(errno);
        return false;
    }
    socklen_t len = sizeof(a);
    ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&a), &len);
    port_ = ntohs(a.sin_port);
    return true;
}

void StreamSource::run(SensorBus& bus, const std::atomic<bool>& stop) {
    auto end_all = [&] {
        for (auto k : {SensorMessage::END_IMU, SensorMessage::END_CAMERA, SensorMessage::END_BARO, SensorMessage::END_LANDED}) {
            SensorMessage e;
            e.kind = k;
            bus.push(std::move(e));
        }
    };
    if (listen_fd_ < 0) {
        std::string err;
        if (!listen(err)) {
            error_ = err;
            end_all();
            return;
        }
    }
    int fd = -1;
    while (!stop && fd < 0) {
        pollfd p{listen_fd_, POLLIN, 0};
        if (::poll(&p, 1, 100) > 0) fd = ::accept(listen_fd_, nullptr, nullptr);
    }
    StreamDecoder dec;
    std::vector<uint8_t> buf(1 << 16);
    std::vector<SensorMessage> msgs;
    while (fd >= 0 && !stop && !dec.ended()) {
        pollfd p{fd, POLLIN, 0};
        if (::poll(&p, 1, 100) <= 0) continue;
        const ssize_t n = ::recv(fd, buf.data(), buf.size(), 0);
        if (n <= 0) break;  // sender gone
        bytes_ += static_cast<size_t>(n);
        msgs.clear();
        if (!dec.feed(buf.data(), static_cast<size_t>(n), msgs)) {
            error_ = dec.error();
            break;
        }
        for (auto& m : msgs) bus.push(std::move(m));
    }
    if (fd >= 0) ::close(fd);
    end_all();
}

// ---------------------------------------------------------------- references

void ReferenceStore::add(const State& s) {
    if (!refs_.empty() && s.t <= refs_.back().t) return;
    refs_.push_back(s);
}

bool ReferenceStore::lookup(Timestamp t, State& out, double max_age_s) const {
    if (interpolate_ground_truth(refs_, t, out)) return true;
    // Live: the newest reference at or before t, if recent.
    if (refs_.empty() || refs_.back().t > t || to_sec(t - refs_.back().t) > max_age_s) return false;
    out = refs_.back();
    out.t = t;
    return true;
}

// ---------------------------------------------------------------- runner

LiveRunner::LiveRunner(Pipeline& pipeline, const BusConfig& cfg) : pipeline_(pipeline), bus_(cfg) {}

LiveRunner::~LiveRunner() {
    request_stop();
    join();
}

void LiveRunner::add_source(std::unique_ptr<SensorSource> s) { sources_.push_back(std::move(s)); }

void LiveRunner::start() {
    if (started_) return;
    started_ = true;
    running_sources_ = static_cast<int>(sources_.size());
    consumer_ = std::thread([this] { consume(); });
    for (auto& s : sources_)
        threads_.emplace_back([this, src = s.get()] {
            src->run(bus_, stop_);
            --running_sources_;
        });
}

void LiveRunner::request_stop() { stop_ = true; }

void LiveRunner::join() {
    if (!started_ || joined_) return;
    for (auto& t : threads_) t.join();
    // Every source is done: whatever is queued is the rest of the data.
    bus_.close();
    consumer_.join();
    joined_ = true;
}

void LiveRunner::consume() {
    for (;;) {
        SensorMessage m;
        if (!bus_.pop(m, std::chrono::milliseconds(50))) {
            if (bus_.closed()) break;  // closed and drained
            continue;
        }
        ++messages_;
        switch (m.kind) {
            case SensorMessage::IMU: pipeline_.push_imu(m.imu); break;
            case SensorMessage::FRAME:
                m.frame.arrival = m.arrival;
                pipeline_.push_frame(std::move(m.frame));
                break;
            case SensorMessage::BARO: pipeline_.push_baro(m.t, m.value); break;
            case SensorMessage::LANDED: pipeline_.push_landed(m.t, m.ivalue); break;
            case SensorMessage::REFERENCE:
                if (refs_) refs_->add(m.ref);
                break;
            case SensorMessage::END_IMU: pipeline_.close_imu(); break;
            case SensorMessage::END_CAMERA: pipeline_.close_camera(); break;
            case SensorMessage::END_BARO: pipeline_.close_baro(); break;
            case SensorMessage::END_LANDED: pipeline_.close_landed(); break;
        }
    }
    pipeline_.close_all();
}

LiveStats LiveRunner::stats() const {
    LiveStats s;
    s.bus = bus_.stats();
    s.messages = messages_;
    return s;
}

}  // namespace vio
