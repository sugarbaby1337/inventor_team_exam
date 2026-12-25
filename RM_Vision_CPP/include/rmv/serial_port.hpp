#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace rmv {

class LinkError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class SerialLink {
public:
    SerialLink(const std::string& port, int baud, double writeTimeoutS);
    ~SerialLink();
    SerialLink(const SerialLink&) = delete;
    SerialLink& operator=(const SerialLink&) = delete;

    std::vector<std::uint8_t> readAvailable();
    void write(const std::vector<std::uint8_t>& data);
    void close();

private:
    int fd_ = -1;
    double writeTimeoutS_ = 0.05;
};

}  // namespace rmv
