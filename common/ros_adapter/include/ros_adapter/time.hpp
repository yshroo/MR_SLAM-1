#pragma once

#include <cstdint>
#include <chrono>

namespace mr_slam {
namespace ros_adapter {

/**
 * @brief Platform-independent time representation
 */
class Time {
public:
    Time() : sec_(0), nsec_(0) {}
    Time(int64_t sec, uint32_t nsec) : sec_(sec), nsec_(nsec) {}

    static Time now();
    static Time fromSec(double t);

    int64_t sec() const { return sec_; }
    uint32_t nsec() const { return nsec_; }

    double toSec() const {
        return static_cast<double>(sec_) + static_cast<double>(nsec_) * 1e-9;
    }

    Time operator+(const Time& other) const {
        int64_t s = sec_ + other.sec_;
        uint32_t ns = nsec_ + other.nsec_;
        if (ns >= 1000000000) {
            s++;
            ns -= 1000000000;
        }
        return Time(s, ns);
    }

    Time operator-(const Time& other) const {
        int64_t s = sec_ - other.sec_;
        int64_t ns = static_cast<int64_t>(nsec_) - static_cast<int64_t>(other.nsec_);
        if (ns < 0) {
            s--;
            ns += 1000000000;
        }
        return Time(s, static_cast<uint32_t>(ns));
    }

    bool operator<(const Time& other) const {
        return (sec_ < other.sec_) || (sec_ == other.sec_ && nsec_ < other.nsec_);
    }

    bool operator>(const Time& other) const {
        return other < *this;
    }

    bool operator<=(const Time& other) const {
        return !(other < *this);
    }

    bool operator>=(const Time& other) const {
        return !(*this < other);
    }

    bool operator==(const Time& other) const {
        return sec_ == other.sec_ && nsec_ == other.nsec_;
    }

    bool operator!=(const Time& other) const {
        return !(*this == other);
    }

private:
    int64_t sec_;
    uint32_t nsec_;
};

/**
 * @brief Duration representation
 */
class Duration {
public:
    Duration() : sec_(0), nsec_(0) {}
    Duration(int64_t sec, uint32_t nsec) : sec_(sec), nsec_(nsec) {}

    static Duration fromSec(double t) {
        int64_t sec = static_cast<int64_t>(t);
        uint32_t nsec = static_cast<uint32_t>((t - sec) * 1e9);
        return Duration(sec, nsec);
    }

    int64_t sec() const { return sec_; }
    uint32_t nsec() const { return nsec_; }

    double toSec() const {
        return static_cast<double>(sec_) + static_cast<double>(nsec_) * 1e-9;
    }

    void sleep() const;

private:
    int64_t sec_;
    uint32_t nsec_;
};

/**
 * @brief Rate controller for loop timing
 */
class Rate {
public:
    explicit Rate(double frequency);

    void sleep();
    Time expectedCycleTime() const;

private:
    Duration period_;
    Time last_time_;
};

}  // namespace ros_adapter
}  // namespace mr_slam
