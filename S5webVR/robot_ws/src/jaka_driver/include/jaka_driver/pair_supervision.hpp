#pragma once

#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string_view>
#include <poll.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

namespace jaka_pair {

inline constexpr std::array<const char*, 5> lock_paths{
    "/home/admin/edg_gate_test/data",
    "/home/admin/edg_gate_test/field_20261223/live/.power.lock",
    "/home/admin/edg_gate_test/field_20261223/live/left.lock",
    "/home/admin/edg_gate_test/field_20261223/live/right.lock",
    "/home/admin/edg_gate_test/jaka_force_edg_continuous/data",
};

inline std::uint64_t monotonic_ns() {
    timespec now{};
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) throw std::runtime_error("pair clock");
    return std::uint64_t(now.tv_sec) * 1000000000 + now.tv_nsec;
}

inline int descriptor(std::string_view value) {
    if (value.empty() || value.size() > 7) throw std::runtime_error("invalid pair descriptor");
    int result = 0;
    for (const auto c : value) {
        if (c < '0' || c > '9') throw std::runtime_error("invalid pair descriptor");
        result = result * 10 + c - '0';
    }
    if (result < 3) throw std::runtime_error("invalid pair descriptor");
    return result;
}

class Session {
    using Packet = std::array<unsigned char, 9>;
    static constexpr std::uint64_t permit_age = 40000000;
    static constexpr std::uint64_t supervisor_age = 50000000;
    int fd_ = -1;
    std::uint64_t last_heartbeat_ = 0;
    std::uint64_t last_permit_ = 0;

    void send_state(char state) {
        Packet packet{};
        packet[0] = state;
        const auto time = monotonic_ns();
        std::memcpy(packet.data() + 1, &time, sizeof(time));
        if (::send(fd_, packet.data(), packet.size(), MSG_DONTWAIT | MSG_NOSIGNAL) != ssize_t(packet.size()))
            throw std::runtime_error("cannot report arm health to pair supervisor");
    }

    void drain() {
        for (;;) {
            Packet packet{};
            const auto size = ::recv(fd_, packet.data(), packet.size(), MSG_DONTWAIT | MSG_TRUNC);
            if (size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;
            if (size < 0 && errno == EINTR) continue;
            if (size != ssize_t(packet.size())) throw std::runtime_error("pair supervisor disconnected");
            std::uint64_t stamp = 0;
            std::memcpy(&stamp, packet.data() + 1, sizeof(stamp));
            if (!stamp || stamp > monotonic_ns() || stamp < last_heartbeat_)
                throw std::runtime_error("invalid pair supervisor clock");
            if (packet[0] == 'S') throw Stopped();
            if (packet[0] != 'P' && packet[0] != 'B') throw std::runtime_error("invalid pair permit");
            last_heartbeat_ = stamp;
            last_permit_ = packet[0] == 'P' ? stamp : 0;
        }
    }

public:
    struct Stopped : std::runtime_error {
        Stopped() : std::runtime_error("pair stopped by operator") {}
    };

    Session() {
        const auto socket = std::getenv("S5_PAIR_FD");
        const auto locks = std::getenv("S5_PAIR_LOCK_FDS");
        if (!socket || !locks) throw std::runtime_error("start through the S5 dual-arm supervisor");
        fd_ = descriptor(socket);
        std::string_view remaining(locks);
        for (const auto* path : lock_paths) {
            const auto split = remaining.find(':');
            const auto fd = descriptor(remaining.substr(0, split));
            struct stat actual{}, expected{};
            if (fstat(fd, &actual) != 0 || lstat(path, &expected) != 0 ||
                actual.st_dev != expected.st_dev || actual.st_ino != expected.st_ino ||
                flock(fd, LOCK_EX | LOCK_NB) != 0)
                throw std::runtime_error("handover project lock missing or busy");
            remaining = split == std::string_view::npos ? std::string_view{} : remaining.substr(split + 1);
        }
        if (!remaining.empty()) throw std::runtime_error("unexpected pair lock descriptors");
        int type = 0;
        socklen_t length = sizeof(type);
        if (getsockopt(fd_, SOL_SOCKET, SO_TYPE, &type, &length) != 0 || type != SOCK_SEQPACKET)
            throw std::runtime_error("invalid pair supervisor transport");
        ucred peer{};
        length = sizeof(peer);
        if (getsockopt(fd_, SOL_SOCKET, SO_PEERCRED, &peer, &length) != 0 || peer.pid != getppid())
            throw std::runtime_error("pair supervisor parent mismatch");
    }

    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;
    ~Session() { fault(); }

    void qualified() {
        send_state('Q');
        const auto deadline = monotonic_ns() + 15000000000;
        while (monotonic_ns() < deadline) {
            pollfd entry{fd_, POLLIN, 0};
            const int rc = ::poll(&entry, 1, 100);
            if (rc < 0 && errno == EINTR) continue;
            if (rc < 0) break;
            if (!rc) continue;
            Packet packet{};
            if (::recv(fd_, packet.data(), packet.size(), MSG_DONTWAIT | MSG_TRUNC) != ssize_t(packet.size())) break;
            if (packet[0] == 'S') throw Stopped();
            if (packet[0] != 'A') break;
            std::memcpy(&last_heartbeat_, packet.data() + 1, sizeof(last_heartbeat_));
            const auto now = monotonic_ns();
            if (last_heartbeat_ && last_heartbeat_ <= now && now - last_heartbeat_ < supervisor_age) return;
            break;
        }
        throw std::runtime_error("both arms did not qualify for EDG startup");
    }

    void poll() {
        drain();
        if (!last_heartbeat_ || monotonic_ns() - last_heartbeat_ >= supervisor_age)
            throw std::runtime_error("pair supervisor heartbeat expired");
    }

    void tick(bool healthy, bool input_ready) {
        poll();
        send_state(healthy ? (input_ready ? 'H' : 'R') : 'W');
    }

    bool motion_permitted() {
        poll();
        return last_permit_ && monotonic_ns() - last_permit_ < permit_age;
    }

    void fault() noexcept {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }
};

}  // namespace jaka_pair
