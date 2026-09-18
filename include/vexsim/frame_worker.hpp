#pragma once
#include <condition_variable>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <utility>

namespace vexsim {
// One long-lived worker for frame physics. The caller joins each returned
// future before accessing simulation data or submitting the next frame.
class FrameWorker {
  std::mutex mutex_;
  std::condition_variable ready_;
  std::function<void()> job_;
  bool stopping_{};
  std::thread thread_;
 public:
  FrameWorker():thread_([this]{
    for(;;){
      std::function<void()> job;
      {std::unique_lock lock(mutex_);ready_.wait(lock,[this]{return stopping_||bool(job_);});
        if(!job_&&stopping_)return;
        job=std::move(job_);job_={};}
      job();
    }
  }){}
  FrameWorker(const FrameWorker&)=delete;
  FrameWorker& operator=(const FrameWorker&)=delete;
  ~FrameWorker(){
    {std::lock_guard lock(mutex_);stopping_=true;}
    ready_.notify_one();thread_.join();
  }
  template<class Fn> auto submit(Fn fn)->std::future<std::invoke_result_t<Fn>> {
    using Result=std::invoke_result_t<Fn>;
    auto task=std::make_shared<std::packaged_task<Result()>>(std::move(fn));auto result=task->get_future();
    {std::lock_guard lock(mutex_);
      if(stopping_||job_)throw std::logic_error("frame worker already has a queued job");
      job_=[task]{(*task)();};}
    ready_.notify_one();return result;
  }
};
}
