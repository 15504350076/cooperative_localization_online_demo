#include "v4l2_capture.h"

#include "SysMsg/SysMsg.h"

#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <iomanip>
#include <limits>
#include <thread>
#include <chrono>

namespace {

volatile std::sig_atomic_t keep_running = 1;

void SignalHandler(int) {
    keep_running = 0;
}

bool ParsePositiveInt(const char* text, int& value) {
    errno = 0;
    char* end = nullptr;
    const long parsed = std::strtol(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0' ||
        parsed <= 0 || parsed > std::numeric_limits<int>::max()) {
        return false;
    }
    value = static_cast<int>(parsed);
    return true;
}

}

int main(int argc, char* argv[]) {
    if (argc != 6) {
        std::cerr << "Usage: " << argv[0]
                  << " <device_path> <image_topic> <width> <height> <fps>" << std::endl;
        std::cerr << "Example: " << argv[0]
                  << " /dev/video0 /camera/image_raw 1280 720 30" << std::endl;
        return EXIT_FAILURE;
    }

    int width = 0;
    int height = 0;
    int fps = 0;
    if (!ParsePositiveInt(argv[3], width) ||
        !ParsePositiveInt(argv[4], height) ||
        !ParsePositiveInt(argv[5], fps)) {
        std::cerr << "Width, height, and fps must be positive integers" << std::endl;
        return EXIT_FAILURE;
    }

    V4L2Capture capture(argv[1]);
    if (!capture.Initialize(width, height, fps)) {
        std::cerr << "Failed to initialize V4L2 capture device" << std::endl;
        return EXIT_FAILURE;
    }

    auto& messager = Msg::Messager::GetMessager();
    if (!messager.Init(argc, argv, "v4l2_yuv_publisher", true)) {
        std::cerr << "Failed to initialize SysMsgRos2" << std::endl;
        return EXIT_FAILURE;
    }
    if (!messager.CreateImagePublisherTopics({argv[2]})) {
        std::cerr << "Failed to create ROS image publisher for " << argv[2] << std::endl;
        messager.Stop();
        return EXIT_FAILURE;
    }
    uint64_t received_frames = 0;
    uint64_t received_bytes = 0;
    auto receive_report_start = std::chrono::steady_clock::now();
    if (!messager.SubscribeImage(
            argv[2],
            [&received_frames, &received_bytes, &receive_report_start](
                sensor_msgs::msg::Image::UniquePtr image) {
                ++received_frames;
                received_bytes += image->data.size();

                const auto now = std::chrono::steady_clock::now();
                const double elapsed =
                    std::chrono::duration<double>(now - receive_report_start).count();
                if (elapsed >= 1.0) {
                    std::cout << std::fixed << std::setprecision(2)
                              << "ROS2 intra-process receive speed: "
                              << received_frames / elapsed << " frames/s, "
                              << received_bytes / elapsed / (1024.0 * 1024.0)
                              << " MiB/s (" << image->width << "x" << image->height
                              << ", " << image->encoding << ")" << std::endl;
                    received_frames = 0;
                    received_bytes = 0;
                    receive_report_start = now;
                }
            })) {
        std::cerr << "Failed to create ROS image subscription for " << argv[2] << std::endl;
        messager.Stop();
        return EXIT_FAILURE;
    }
    if (!messager.StartAsync()) {
        std::cerr << "Failed to start SysMsgRos2 executor" << std::endl;
        messager.Stop();
        return EXIT_FAILURE;
    }

    std::signal(SIGINT, SignalHandler);
    std::signal(SIGTERM, SignalHandler);
    if (!capture.StartCapture(argv[2])) {
        std::cerr << "Failed to start frame capture" << std::endl;
        messager.Stop();
        return EXIT_FAILURE;
    }

    std::cout << "Capturing and publishing. Press Ctrl+C to stop." << std::endl;
    while (keep_running && capture.IsCapturing()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    const bool capture_failed = keep_running && !capture.IsCapturing();
    capture.StopCapture();
    messager.Stop();
    return capture_failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
