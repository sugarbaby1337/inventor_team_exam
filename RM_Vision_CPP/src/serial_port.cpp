#include "rmv/serial_port.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>

#ifdef __linux__
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace rmv {
namespace {

#ifdef __linux__
speed_t baudConstant(int baud) {
    switch (baud) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 500000: return B500000;
        case 576000: return B576000;
        case 921600: return B921600;
        case 1000000: return B1000000;
        case 1152000: return B1152000;
        case 1500000: return B1500000;
        case 2000000: return B2000000;
        default: return 0;
    }
}
#endif

}  // namespace

SerialLink::SerialLink(const std::string& port, int baud, double writeTimeoutS)
    : writeTimeoutS_(writeTimeoutS) {
#ifdef __linux__
    const speed_t speed = baudConstant(baud);
    if (speed == 0) {
        throw LinkError("不支持的串口波特率: " + std::to_string(baud));
    }
    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        throw LinkError("打开串口 " + port + " 失败: " + std::strerror(errno) +
                        "。检查 /dev/serial0 是否存在、串口登录是否关闭、当前用户是否在 dialout 组。");
    }
    termios options{};
    if (::tcgetattr(fd_, &options) != 0) {
        const std::string reason = std::strerror(errno);
        ::close(fd_);
        fd_ = -1;
        throw LinkError("读取串口配置失败: " + reason);
    }
    // Equivalent raw 8N1 setup without relying on cfmakeraw's feature-test macro.
    options.c_iflag &= ~static_cast<tcflag_t>(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR |
                                              IGNCR | ICRNL | IXON);
    options.c_oflag &= ~static_cast<tcflag_t>(OPOST);
    options.c_lflag &= ~static_cast<tcflag_t>(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    options.c_cflag &= ~static_cast<tcflag_t>(CSIZE);
    options.c_cflag |= static_cast<tcflag_t>(CS8);
    options.c_cflag &= ~static_cast<tcflag_t>(PARENB | CSTOPB | CRTSCTS);
    options.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);
    options.c_iflag &= ~static_cast<tcflag_t>(IXON | IXOFF | IXANY);
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;
    ::cfsetispeed(&options, speed);
    ::cfsetospeed(&options, speed);
    if (::tcsetattr(fd_, TCSANOW, &options) != 0) {
        const std::string reason = std::strerror(errno);
        ::close(fd_);
        fd_ = -1;
        throw LinkError("配置串口 " + port + " 失败: " + reason);
    }
    ::tcflush(fd_, TCIOFLUSH);
#else
    (void)port;
    (void)baud;
    (void)fd_;
    (void)writeTimeoutS_;
    throw LinkError("串口后端仅支持 Linux（termios）；本机可用 --no-serial 做离线测试。");
#endif
}

SerialLink::~SerialLink() { close(); }

void SerialLink::close() {
#ifdef __linux__
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
#endif
}

std::vector<std::uint8_t> SerialLink::readAvailable() {
    std::vector<std::uint8_t> result;
#ifdef __linux__
    if (fd_ < 0) {
        throw LinkError("串口尚未打开");
    }
    std::uint8_t buffer[512];
    for (;;) {
        const ssize_t count = ::read(fd_, buffer, sizeof(buffer));
        if (count > 0) {
            result.insert(result.end(), buffer, buffer + count);
            continue;
        }
        if (count == 0) {
            break;
        }
        if (errno == EINTR) {
            continue;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
        }
        throw LinkError(std::string("串口读取失败: ") + std::strerror(errno));
    }
#endif
    return result;
}

void SerialLink::write(const std::vector<std::uint8_t>& data) {
#ifdef __linux__
    if (fd_ < 0) {
        throw LinkError("串口尚未打开");
    }
    std::size_t sent = 0;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                              std::chrono::duration<double>(writeTimeoutS_));
    while (sent < data.size()) {
        const ssize_t count = ::write(fd_, data.data() + sent, data.size() - sent);
        if (count > 0) {
            sent += static_cast<std::size_t>(count);
            continue;
        }
        if (count < 0 && errno == EINTR) {
            continue;
        }
        if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) {
                throw LinkError("串口写入超时");
            }
            const auto remainingMs =
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
            pollfd descriptor{};
            descriptor.fd = fd_;
            descriptor.events = POLLOUT;
            const int status = ::poll(&descriptor, 1, static_cast<int>(std::max<long long>(1, remainingMs)));
            if (status < 0 && errno != EINTR) {
                throw LinkError(std::string("串口等待写入失败: ") + std::strerror(errno));
            }
            continue;
        }
        throw LinkError(std::string("串口写入失败: ") + std::strerror(errno));
    }
#else
    (void)data;
    (void)writeTimeoutS_;
    throw LinkError("串口后端仅支持 Linux（termios）");
#endif
}

}  // namespace rmv
