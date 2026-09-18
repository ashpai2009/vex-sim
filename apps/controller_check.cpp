#include "vexsim/v5_usb.hpp"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <thread>

int main(int argc,char** argv){try {
  double seconds=20;
  if(argc>2)throw std::runtime_error("Usage: vex-controller-check [seconds, 1..600]");
  if(argc==2){size_t used{};seconds=std::stod(argv[1],&used);if(used!=std::string(argv[1]).size()||!(seconds>=1&&seconds<=600))throw std::runtime_error("Duration must be 1..600 seconds");}
  vexsim::V5UsbInput input;
  if(!input.error().empty()){std::cerr<<input.error()<<"\nSee docs/V5_CONTROLLER.md for macOS permissions.\n";return 2;}
  std::cout<<"Direct V5 USB check (input only; no Brain or firmware needed).\nPress buttons and move sticks; unplug/replug to check reconnect.\n"<<std::flush;
  std::array<std::uint8_t,8> previous{};bool present=false,connected=false;
  const auto start=std::chrono::steady_clock::now();
  while(std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<seconds){
    const auto frame=input.poll();const bool found=input.device_present();
    if(found!=present){std::cout<<(found?"V5 USB device detected":"V5 USB device removed")<<'\n';present=found;}
    if(frame.connected!=connected){std::cout<<(frame.connected?"Live USB input":"USB input neutralized / waiting")<<'\n';connected=frame.connected;}
    const auto report=input.last_report();bool changed=false;
    for(size_t i=0;i<report.size();++i)if(i>=3&&i<=6?std::abs(int(report[i])-int(previous[i]))>=8:report[i]!=previous[i])changed=true;
    if(frame.connected&&changed){
      std::printf("LX %+4d LY %+4d RX %+4d RY %+4d |",frame.sticks[0],frame.sticks[1],frame.sticks[2],frame.sticks[3]);
      for(const char* name:{"l1","l2","r1","r2","y","b","x","a","up","down","left","right"})if(vexsim::v5_button(frame,name))std::printf(" %s",name);
      std::printf(" | raw:");for(auto byte:report)std::printf(" %02x",unsigned(byte));std::puts("");previous=report;
    }
    std::cout<<std::flush;std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  std::cout<<"Valid USB reports: "<<input.reports()<<'\n';
  if(!input.reports()){std::cerr<<"No live V5 joystick reports. Check Controller power, data cable and macOS permissions.\n";return 1;}
  return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
