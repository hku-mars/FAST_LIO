#pragma once
#include <atomic>
#include <chrono>
#include <sstream>
#include <thread>
#include <rclcpp/rclcpp.hpp>

// Single-writer callback progress, sampled independently of the ROS executor.
// No map access, sensor locks or DDS discovery calls from the watchdog.
struct ScanDiagnostics {
    std::atomic<const char *> stage{"startup"};
    std::atomic<long> lidar{0}, imu{0}, paired{0}, states{0}, scans_done{0}, lost{0};
    std::atomic<long> lidar_queue{0}, imu_queue{0}, raw_points{0}, kept_points{0}, effective{0};
    std::atomic<int64_t> lidar_ns{0}, imu_ns{0}, end_ns{0}, state_ns{0};
    std::atomic<int64_t> rx_ms{0}, imu_ms{0}, state_ms{0}, tick_ms{0};
    static int64_t now() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    void monitor(rclcpp::Logger logger, const std::atomic<bool>& done) {
        const auto start = now();
        bool stalled = false;
        while (!done) {
            for (int i=0; i<10 && !done; ++i)
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            if (done || !rclcpp::ok()) break;
            const auto time = now();
            auto age = [time,start](int64_t last){return time - (last ? last : start);};
            const auto rx = age(rx_ms), input = age(imu_ms), output = age(state_ms), tick = age(tick_ms);
            const bool stale = rx >= 1000 || input >= 1000 || output >= 1000 || tick >= 1000;
            std::ostringstream line;
            line << "[LIO_PIPELINE] stage=" << stage.load() << " executor_age_ms=" << tick
                 << " lidar_rx=" << lidar.load() << " lidar_age_ms=" << rx << " lidar_ns=" << lidar_ns.load()
                 << " dds_lost=" << lost.load() << " imu_rx=" << imu.load() << " imu_age_ms=" << input
                 << " imu_ns=" << imu_ns.load() << " lidar_queue=" << lidar_queue.load()
                 << " imu_queue=" << imu_queue.load() << " sync_end_ns=" << end_ns.load()
                 << " paired=" << paired.load() << " states=" << states.load()
                 << " state_age_ms=" << output << " state_ns=" << state_ns.load()
                 << " completed=" << scans_done.load() << " raw=" << raw_points.load()
                 << " filtered=" << kept_points.load() << " effective=" << effective.load();
            if (stale || stalled)
                RCLCPP_WARN(logger, "%s %s", line.str().c_str(), stale ? "STALE" : "RESUMED");
            else
                RCLCPP_INFO(logger, "%s", line.str().c_str());
            stalled = stale;
        }
    }
};
