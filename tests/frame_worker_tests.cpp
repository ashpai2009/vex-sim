#include "vexsim/frame_worker.hpp"
#include <atomic>
#include <iostream>
#include <stdexcept>
int main(){try{
  vexsim::FrameWorker worker;
  auto thread=worker.submit([]{return std::this_thread::get_id();}).get();
  if(thread==std::this_thread::get_id())throw std::runtime_error("physics ran on the render thread");
  for(int i=0;i<1000;++i){auto job=worker.submit([thread,i]{
    if(thread!=std::this_thread::get_id())throw std::runtime_error("worker recreated between frames");return i+1;});
    if(job.get()!=i+1)throw std::runtime_error("lost frame result");}
  bool propagated=false;try{worker.submit([]()->int{throw std::runtime_error("physics failure");}).get();}catch(const std::runtime_error&){propagated=true;}
  if(!propagated||worker.submit([]{return 42;}).get()!=42)throw std::runtime_error("exception handoff broke the worker");
  std::atomic<bool> finished=false;std::future<void> pending;
  {vexsim::FrameWorker shutting_down;pending=shutting_down.submit([&]{finished=true;});}
  pending.get();if(!finished)throw std::runtime_error("shutdown abandoned physics while simulation could be destroyed");
  std::cout<<"PASS persistent frame worker, result/exception handoff, shutdown joins pending physics\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
