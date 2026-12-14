#pragma once

#include "image_processor.h"
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

namespace arc_rqt_plugins
{
struct ReadyFrame
{
  ImageMessage message;
  ImageResult result;
  uint64_t generation = 0;
  double process_ms = 0.0;
};

class FramePipeline
{
public:
  explicit FramePipeline(std::function<void()> on_frame_ready);
  ~FramePipeline();

  static ImageResult processFrame(const ImageMessage & message, const Settings & settings, int rotation);

  uint64_t resetGeneration(const Settings & settings, int rotation, bool paused);
  void updateConfig(const Settings & settings, int rotation, bool paused, bool drop_ready = true);
  void submit(ImageMessage message, uint64_t expected_generation);
  void submitLatest(ImageMessage message);
  std::optional<ReadyFrame> takeReady(bool paused);
  double workerCpuSeconds() const;
  void stop();

private:
  struct State
  {
    std::mutex mutex;
    std::condition_variable cv;
    bool stop = false;
    bool paused = false;
    uint64_t generation = 0;
    Settings settings;
    int rotation = 0;
    std::optional<ImageMessage> job;
    uint64_t job_generation = 0;
    std::optional<ReadyFrame> ready;
    std::atomic<bool> present_scheduled{false};
    std::atomic<double> worker_cpu_s{0.0};
  };

  static void workerLoop(const std::shared_ptr<State> & state, std::function<void()> on_frame_ready);

  std::shared_ptr<State> state_;
  std::thread worker_;
};
}
