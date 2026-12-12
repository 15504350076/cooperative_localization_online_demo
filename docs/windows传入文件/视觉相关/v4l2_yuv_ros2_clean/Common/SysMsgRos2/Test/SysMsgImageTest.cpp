#include "SysMsg/SysMsg.h"

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <thread>

int main(int argc, char* argv[])
{
  auto& messager = Msg::Messager::GetMessager();
  if (!messager.Init(argc, argv, "SysMsgImageTest", true) ||
      !messager.CreateImagePublisherTopics({"image_test"})) {
    std::cerr << "Failed to initialize SysMsg image publisher" << std::endl;
    return EXIT_FAILURE;
  }

  std::atomic<bool> received{false};
  std::atomic<size_t> received_size{0};
  if (!messager.SubscribeImage(
        "image_test",
        [&received, &received_size](sensor_msgs::msg::Image::UniquePtr image) {
          received_size = image->data.size();
          received = true;
        }) ||
      !messager.StartAsync()) {
    std::cerr << "Failed to initialize SysMsg image subscriber" << std::endl;
    messager.Stop();
    return EXIT_FAILURE;
  }

  auto image = std::make_unique<sensor_msgs::msg::Image>();
  image->width = 2;
  image->height = 2;
  image->encoding = "nv12";
  image->step = 2;
  image->data = {0, 1, 2, 3, 4, 5};
  if (!messager.PublishImage("image_test", std::move(image))) {
    std::cerr << "Failed to publish test image" << std::endl;
    messager.Stop();
    return EXIT_FAILURE;
  }

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (!received && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  messager.Stop();

  if (!received || received_size != 6) {
    std::cerr << "Intra-process image was not received intact" << std::endl;
    return EXIT_FAILURE;
  }

  std::cout << "Intra-process image received successfully" << std::endl;
  return EXIT_SUCCESS;
}
