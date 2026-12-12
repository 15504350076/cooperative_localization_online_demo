#ifndef V4L2_CAPTURE_H
#define V4L2_CAPTURE_H

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <linux/videodev2.h>
#include <string>
#include <thread>

struct buffer {
    void* start = nullptr;
    size_t length = 0;
};

class V4L2Capture {
public:
    explicit V4L2Capture(const std::string& device_path);
    ~V4L2Capture();

    bool Initialize(int width, int height, int fps);
    bool StartCapture(const std::string& topic);
    void StopCapture();
    bool IsCapturing() const;

private:
    std::string device_path_;
    std::string topic_;
    int fd_v4l2_;
    buffer* buffers_;
    int n_buffers_;
    int width_;
    int height_;
    int fps_;
    uint32_t input_format_;
    size_t bytes_per_line_;
    size_t frame_size_;
    bool is_streaming_;
    std::thread capture_thread_;
    std::atomic<bool> is_capturing_;

    bool OpenDevice();
    bool PrintCapabilities();
    bool SetFormat();
    bool InitV4L2Buffers();
    bool StartStreaming();
    bool StopStreaming();
    void CloseDevice();
    void CaptureLoop();
};

#endif
