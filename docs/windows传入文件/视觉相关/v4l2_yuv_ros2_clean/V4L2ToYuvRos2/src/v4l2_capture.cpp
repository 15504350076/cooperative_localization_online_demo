#include "v4l2_capture.h"

#include "SysMsg/SysMsg.h"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <unistd.h>
#include <chrono>

V4L2Capture::V4L2Capture(const std::string& device_path)
    : device_path_(device_path),
      fd_v4l2_(-1),
      buffers_(nullptr),
      n_buffers_(0),
      width_(0),
      height_(0),
      fps_(0),
      input_format_(V4L2_PIX_FMT_NV12),
      bytes_per_line_(0),
      frame_size_(0),
      is_streaming_(false),
      is_capturing_(false) {
}

V4L2Capture::~V4L2Capture() {
    StopCapture();
    CloseDevice();
}

bool V4L2Capture::Initialize(int width, int height, int fps) {
    if (width <= 0 || height <= 0 || fps <= 0 || width % 2 != 0 || height % 2 != 0) {
        std::cerr << "NV12 capture requires positive, even width and height and positive fps"
                  << std::endl;
        return false;
    }

    width_ = width;
    height_ = height;
    fps_ = fps;

    if (!OpenDevice() || !PrintCapabilities() || !SetFormat() ||
        !InitV4L2Buffers() || !StartStreaming()) {
        return false;
    }

    return true;
}

bool V4L2Capture::StartCapture(const std::string& topic) {
    if (is_capturing_.load()) {
        std::cerr << "Already capturing" << std::endl;
        return false;
    }
    if (topic.empty()) {
        std::cerr << "ROS image topic must not be empty" << std::endl;
        return false;
    }

    topic_ = topic;
    is_capturing_ = true;
    capture_thread_ = std::thread(&V4L2Capture::CaptureLoop, this);
    std::cout << "Publishing NV12 frames on " << topic_ << std::endl;
    return true;
}

void V4L2Capture::StopCapture() {
    is_capturing_ = false;
    if (capture_thread_.joinable()) {
        capture_thread_.join();
    }
}

bool V4L2Capture::IsCapturing() const {
    return is_capturing_.load();
}

bool V4L2Capture::OpenDevice() {
    fd_v4l2_ = open(device_path_.c_str(), O_RDWR | O_NONBLOCK, 0);
    if (fd_v4l2_ == -1) {
        perror("Opening video device");
        return false;
    }
    return true;
}

bool V4L2Capture::PrintCapabilities() {
    struct v4l2_capability cap = {};
    if (ioctl(fd_v4l2_, VIDIOC_QUERYCAP, &cap) < 0) {
        perror("Querying capabilities");
        return false;
    }

    const uint32_t capabilities =
        (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
    if (!(capabilities & V4L2_CAP_VIDEO_CAPTURE_MPLANE) ||
        !(capabilities & V4L2_CAP_STREAMING)) {
        std::cerr << "Device must support multi-plane video capture and streaming" << std::endl;
        return false;
    }

    std::cout << "Driver: " << cap.driver << ", card: " << cap.card << std::endl;
    return true;
}

bool V4L2Capture::SetFormat() {
    struct v4l2_format fmt = {};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fmt.fmt.pix_mp.width = static_cast<uint32_t>(width_);
    fmt.fmt.pix_mp.height = static_cast<uint32_t>(height_);
    fmt.fmt.pix_mp.field = V4L2_FIELD_ANY;
    fmt.fmt.pix_mp.pixelformat = input_format_;
    fmt.fmt.pix_mp.num_planes = 1;

    if (ioctl(fd_v4l2_, VIDIOC_S_FMT, &fmt) < 0) {
        perror("Setting V4L2 format to NV12");
        return false;
    }
    if (fmt.fmt.pix_mp.pixelformat != V4L2_PIX_FMT_NV12 ||
        fmt.fmt.pix_mp.num_planes != 1 ||
        fmt.fmt.pix_mp.width == 0 || fmt.fmt.pix_mp.height == 0 ||
        fmt.fmt.pix_mp.width > static_cast<uint32_t>(std::numeric_limits<int>::max()) ||
        fmt.fmt.pix_mp.height > static_cast<uint32_t>(std::numeric_limits<int>::max()) ||
        fmt.fmt.pix_mp.width % 2 != 0 || fmt.fmt.pix_mp.height % 2 != 0) {
        std::cerr << "V4L2 device did not provide single-plane NV12 with even dimensions"
                  << std::endl;
        return false;
    }

    width_ = static_cast<int>(fmt.fmt.pix_mp.width);
    height_ = static_cast<int>(fmt.fmt.pix_mp.height);
    bytes_per_line_ = std::max<size_t>(fmt.fmt.pix_mp.plane_fmt[0].bytesperline, width_);
    if (bytes_per_line_ > std::numeric_limits<uint32_t>::max() ||
        bytes_per_line_ > std::numeric_limits<size_t>::max() / height_) {
        std::cerr << "V4L2 frame dimensions or stride are too large" << std::endl;
        return false;
    }
    const size_t y_plane_size = bytes_per_line_ * height_;
    if (y_plane_size > std::numeric_limits<size_t>::max() - y_plane_size / 2) {
        std::cerr << "V4L2 frame dimensions or stride are too large" << std::endl;
        return false;
    }
    frame_size_ = y_plane_size + y_plane_size / 2;

    struct v4l2_streamparm parameters = {};
    parameters.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    parameters.parm.capture.timeperframe.numerator = 1;
    parameters.parm.capture.timeperframe.denominator = static_cast<uint32_t>(fps_);
    if (ioctl(fd_v4l2_, VIDIOC_S_PARM, &parameters) < 0) {
        std::cerr << "Unable to set requested V4L2 frame rate; using device default: "
                  << std::strerror(errno) << std::endl;
    }

    std::cout << "Capturing " << width_ << "x" << height_ << " NV12 at " << fps_
              << " fps, stride " << bytes_per_line_ << std::endl;
    return true;
}

bool V4L2Capture::InitV4L2Buffers() {
    struct v4l2_requestbuffers request = {};
    request.count = 4;
    request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    request.memory = V4L2_MEMORY_MMAP;
    if (ioctl(fd_v4l2_, VIDIOC_REQBUFS, &request) < 0) {
        perror("Requesting V4L2 buffers");
        return false;
    }
    if (request.count == 0) {
        std::cerr << "V4L2 device allocated no capture buffers" << std::endl;
        return false;
    }

    n_buffers_ = static_cast<int>(request.count);
    buffers_ = new buffer[n_buffers_]();
    for (int i = 0; i < n_buffers_; ++i) {
        struct v4l2_plane planes[VIDEO_MAX_PLANES] = {};
        struct v4l2_buffer buf = {};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = static_cast<uint32_t>(i);
        buf.m.planes = planes;
        buf.length = 1;

        if (ioctl(fd_v4l2_, VIDIOC_QUERYBUF, &buf) < 0) {
            perror("Querying V4L2 buffer");
            return false;
        }
        if (buf.length < 1 || buf.m.planes[0].length < frame_size_) {
            std::cerr << "V4L2 buffer is too small for the negotiated NV12 frame" << std::endl;
            return false;
        }

        buffers_[i].length = buf.m.planes[0].length;
        buffers_[i].start = mmap(nullptr, buffers_[i].length, PROT_READ | PROT_WRITE,
                                 MAP_SHARED, fd_v4l2_, buf.m.planes[0].m.mem_offset);
        if (buffers_[i].start == MAP_FAILED) {
            buffers_[i].start = nullptr;
            perror("Mapping V4L2 buffer");
            return false;
        }
        if (ioctl(fd_v4l2_, VIDIOC_QBUF, &buf) < 0) {
            perror("Queuing V4L2 buffer");
            return false;
        }
    }
    return true;
}

bool V4L2Capture::StartStreaming() {
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (ioctl(fd_v4l2_, VIDIOC_STREAMON, &type) < 0) {
        perror("Starting V4L2 streaming");
        return false;
    }
    is_streaming_ = true;
    return true;
}

bool V4L2Capture::StopStreaming() {
    if (!is_streaming_) {
        return true;
    }
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (ioctl(fd_v4l2_, VIDIOC_STREAMOFF, &type) < 0) {
        perror("Stopping V4L2 streaming");
        is_streaming_ = false;
        return false;
    }
    is_streaming_ = false;
    return true;
}

void V4L2Capture::CloseDevice() {
    StopStreaming();
    if (buffers_) {
        for (int i = 0; i < n_buffers_; ++i) {
            if (buffers_[i].start) {
                munmap(buffers_[i].start, buffers_[i].length);
            }
        }
        delete[] buffers_;
        buffers_ = nullptr;
        n_buffers_ = 0;
    }
    if (fd_v4l2_ != -1) {
        close(fd_v4l2_);
        fd_v4l2_ = -1;
    }
}

void V4L2Capture::CaptureLoop() {
    uint64_t sent_frames = 0;
    uint64_t sent_bytes = 0;
    auto report_start = std::chrono::steady_clock::now();

    while (is_capturing_.load()) {
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(fd_v4l2_, &fds);

        struct timeval timeout = {};
        timeout.tv_sec = 2;
        const int ready = select(fd_v4l2_ + 1, &fds, nullptr, nullptr, &timeout);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            perror("Waiting for V4L2 frame");
            break;
        }
        if (ready == 0) {
            continue;
        }

        struct v4l2_plane planes[VIDEO_MAX_PLANES] = {};
        struct v4l2_buffer buf = {};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.m.planes = planes;
        buf.length = 1;
        if (ioctl(fd_v4l2_, VIDIOC_DQBUF, &buf) < 0) {
            if (errno == EAGAIN || errno == EINTR) {
                continue;
            }
            perror("Dequeuing V4L2 frame");
            break;
        }

        bool frame_published = false;
        if (buf.index >= static_cast<uint32_t>(n_buffers_)) {
            std::cerr << "V4L2 returned invalid buffer index " << buf.index << std::endl;
            break;
        }

        const size_t data_offset = planes[0].data_offset;
        const size_t bytes_used = planes[0].bytesused;
        if (data_offset <= buffers_[buf.index].length &&
            bytes_used >= data_offset &&
            bytes_used - data_offset >= frame_size_ &&
            frame_size_ <= buffers_[buf.index].length - data_offset) {
            auto image = std::make_unique<sensor_msgs::msg::Image>();
            image->header.stamp.sec = static_cast<int32_t>(buf.timestamp.tv_sec);
            image->header.stamp.nanosec =
                static_cast<uint32_t>(buf.timestamp.tv_usec) * 1000U;
            image->width = static_cast<uint32_t>(width_);
            image->height = static_cast<uint32_t>(height_);
            image->encoding = "nv12";
            image->is_bigendian = 0;
            image->step = static_cast<uint32_t>(bytes_per_line_);
            const auto* frame_data =
                static_cast<const uint8_t*>(buffers_[buf.index].start) + data_offset;
            image->data.assign(frame_data, frame_data + frame_size_);
            const size_t image_size = image->data.size();
            frame_published =
                Msg::Messager::GetMessager().PublishImage(topic_, std::move(image));
            if (frame_published) {
                ++sent_frames;
                sent_bytes += image_size;
            }
            if (!frame_published) {
                std::cerr << "Failed to publish image on ROS topic " << topic_ << std::endl;
            }
        } else {
            std::cerr << "Skipping incomplete or invalid NV12 frame from V4L2" << std::endl;
        }

        buf.m.planes = planes;
        buf.length = 1;
        if (ioctl(fd_v4l2_, VIDIOC_QBUF, &buf) < 0) {
            perror("Requeuing V4L2 buffer");
            break;
        }

        const auto now = std::chrono::steady_clock::now();
        const double elapsed = std::chrono::duration<double>(now - report_start).count();
        if (elapsed >= 1.0) {
            std::cout << std::fixed << std::setprecision(2)
                      << "ROS2 send speed: " << sent_frames / elapsed << " frames/s, "
                      << sent_bytes / elapsed / (1024.0 * 1024.0) << " MiB/s"
                      << std::endl;
            sent_frames = 0;
            sent_bytes = 0;
            report_start = now;
        }
    }

    is_capturing_ = false;
}
