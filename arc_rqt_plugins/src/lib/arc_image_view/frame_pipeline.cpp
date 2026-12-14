#include "frame_pipeline.h"

#include "benchmark_overlay.h"
#include <chrono>
#include <sys/resource.h>
#include <QTransform>

namespace arc_rqt_plugins
{
ImageResult FramePipeline::processFrame(
  const ImageMessage & message, const Settings & settings, int rotation)
{
  ImageResult result = std::visit(
    [&settings](const auto & msg) {return process(*msg, settings);}, message);
  if (rotation != 0 && !result.image.isNull()) {
    result.image = result.image.transformed(QTransform().rotate(rotation));
    if (!result.values.empty()) {
      cv::Mat rotated;
      const int code = rotation == 90 ? cv::ROTATE_90_CLOCKWISE :
        rotation == 180 ? cv::ROTATE_180 : cv::ROTATE_90_COUNTERCLOCKWISE;
      cv::rotate(result.values, rotated, code);
      result.values = std::move(rotated);
    }
  }
  return result;
}

FramePipeline::FramePipeline(std::function<void()> on_frame_ready)
: state_(std::make_shared<State>())
{
  worker_ = std::thread(
    [state = state_, cb = std::move(on_frame_ready)]() mutable {
      workerLoop(state, std::move(cb));
    });
}

FramePipeline::~FramePipeline()
{
  stop();
}

uint64_t FramePipeline::resetGeneration(const Settings & settings, int rotation, bool paused)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  const uint64_t gen = ++state_->generation;
  state_->paused = paused;
  state_->settings = settings;
  state_->rotation = rotation;
  state_->job.reset();
  state_->ready.reset();
  return gen;
}

void FramePipeline::updateConfig(
  const Settings & settings, int rotation, bool paused, bool drop_ready)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->paused = paused;
  state_->settings = settings;
  state_->rotation = rotation;
  if (drop_ready) {state_->ready.reset();}
}

void FramePipeline::submit(ImageMessage message, uint64_t expected_generation)
{
  bool notify = false;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (!state_->stop && !state_->paused && state_->generation == expected_generation) {
      state_->job = std::move(message);
      state_->job_generation = expected_generation;
      notify = true;
    }
  }
  if (notify) {state_->cv.notify_one();}
}

void FramePipeline::submitLatest(ImageMessage message)
{
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->stop) {return;}
    state_->job = std::move(message);
    state_->job_generation = state_->generation;
  }
  state_->cv.notify_one();
}

std::optional<ReadyFrame> FramePipeline::takeReady(bool paused)
{
  state_->present_scheduled.store(false, std::memory_order_release);
  std::optional<ReadyFrame> frame;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (!paused && state_->ready && state_->ready->generation == state_->generation) {
      frame = std::move(state_->ready);
    }
    state_->ready.reset();
  }
  return frame;
}

double FramePipeline::workerCpuSeconds() const
{
  return state_->worker_cpu_s.load(std::memory_order_relaxed);
}

void FramePipeline::stop()
{
  if (state_) {
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->stop = true;
      state_->job.reset();
      state_->ready.reset();
    }
    state_->cv.notify_all();
  }
  if (worker_.joinable()) {worker_.join();}
}

void FramePipeline::workerLoop(
  const std::shared_ptr<State> & state, std::function<void()> on_frame_ready)
{
  while (true) {
    ImageMessage message;
    Settings settings;
    int rotation = 0;
    uint64_t generation = 0;
    {
      std::unique_lock<std::mutex> lock(state->mutex);
      state->cv.wait(lock, [&state]() {return state->stop || state->job.has_value();});
      if (state->stop) {return;}
      message = std::move(*state->job);
      state->job.reset();
      generation = state->job_generation;
      settings = state->settings;
      rotation = state->rotation;
    }
    const auto t0 = std::chrono::steady_clock::now();
    ImageResult result = processFrame(message, settings, rotation);
    const double process_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
#ifdef RUSAGE_THREAD
    state->worker_cpu_s.store(cpuSeconds(RUSAGE_THREAD), std::memory_order_relaxed);
#endif

    bool notify_ui = false;
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      if (state->stop || state->paused || generation != state->generation) {
        continue;
      }
      state->ready = ReadyFrame{std::move(message), std::move(result), generation, process_ms};
      if (!state->present_scheduled.exchange(true, std::memory_order_acq_rel)) {
        notify_ui = true;
      }
    }
    if (notify_ui && on_frame_ready) {on_frame_ready();}
  }
}
}
