#include "vexsim/v5_usb.hpp"
#include <IOKit/hid/IOHIDManager.h>
#include <mach/mach_time.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <vector>

namespace vexsim {
bool V5UsbReceiver::consume(std::span<const std::uint8_t> bytes,double arrived_at) {
  if(bytes.size()!=8 || bytes[0]!=1 || bytes[7]>8 || !std::isfinite(arrived_at))return false;
  for(size_t i=3;i<7;++i)if(bytes[i]>254)return false;
  if(received_ && arrived_at<=received_at_)return false;
  V5Frame frame;frame.connected=true;frame.sequence=static_cast<std::uint32_t>(++reports_);
  frame.sticks={int(bytes[3])-127,127-int(bytes[4]),int(bytes[5])-127,127-int(bytes[6])};
  const unsigned raw=bytes[1]|(unsigned(bytes[2])<<8);
  // All twelve physical buttons verified against the connected Controller on macOS.
  auto map=[&](unsigned bit,V5Button button){if(raw&(1u<<bit))frame.buttons|=1u<<static_cast<unsigned>(button);};
  map(4,V5Button::L1);map(6,V5Button::L2);map(5,V5Button::R1);map(7,V5Button::R2);
  map(2,V5Button::Y);map(0,V5Button::B);map(3,V5Button::X);map(1,V5Button::A);
  map(12,V5Button::Up);map(13,V5Button::Down);map(14,V5Button::Left);map(15,V5Button::Right);
  const int hat=bytes[7];
  auto direction=[&](bool down,V5Button button){if(down)frame.buttons|=1u<<static_cast<unsigned>(button);};
  direction(hat==7||hat==0||hat==1,V5Button::Up);
  direction(hat==3||hat==4||hat==5,V5Button::Down);
  direction(hat==5||hat==6||hat==7,V5Button::Left);
  direction(hat==1||hat==2||hat==3,V5Button::Right);
  std::copy(bytes.begin(),bytes.end(),report_.begin());
  latest_=frame;received_=true;received_at_=arrived_at;return true;
}
V5Frame V5UsbReceiver::state(double now) const {
  if(!received_ || !std::isfinite(now) || now<received_at_ || now-received_at_>V5Receiver::timeout_s)return {};
  return latest_;
}
void V5UsbReceiver::disconnect(){received_=false;latest_={};report_={};}

namespace {
double mach_seconds(std::uint64_t ticks) {
  static const double scale=[] {mach_timebase_info_data_t info{};mach_timebase_info(&info);return double(info.numer)/info.denom*1e-9;}();
  return double(ticks)*scale;
}
CFStringRef run_mode(){return CFSTR("VexSimV5USBInput");}
}
struct V5UsbInput::Impl {
  IOHIDManagerRef manager{};
  CFRunLoopRef loop{};
  std::vector<IOHIDDeviceRef> devices;
  V5UsbReceiver receiver;
  std::string error;
  bool opened{};
  static void matched(void* context,IOReturn result,void*,IOHIDDeviceRef device) {
    auto& self=*static_cast<Impl*>(context);
    if(result!=kIOReturnSuccess)return;
    if(std::find(self.devices.begin(),self.devices.end(),device)==self.devices.end())self.devices.push_back(device);
  }
  static void removed(void* context,IOReturn,void*,IOHIDDeviceRef device) {
    auto& self=*static_cast<Impl*>(context);
    if(!self.devices.empty() && self.devices.front()==device)self.receiver.disconnect();
    self.devices.erase(std::remove(self.devices.begin(),self.devices.end(),device),self.devices.end());
  }
  static void input(void* context,IOReturn result,void* sender,IOHIDReportType type,
                    std::uint32_t id,std::uint8_t* report,CFIndex length,std::uint64_t stamp) {
    auto& self=*static_cast<Impl*>(context);
    if(self.devices.empty() || self.devices.front()!=sender)return;
    if(result!=kIOReturnSuccess){self.receiver.disconnect();return;}
    if(type!=kIOHIDReportTypeInput || id!=1 || length!=8 || !report)return;
    // Use the arrival timestamp, so reports queued during a UI stall cannot
    // restart a motor after the 200 ms watchdog has expired.
    self.receiver.consume({report,8},mach_seconds(stamp));
  }
  Impl() {
    manager=IOHIDManagerCreate(kCFAllocatorDefault,kIOHIDOptionsTypeNone);
    if(!manager)throw std::runtime_error("Cannot create V5 USB input reader");
    auto match=CFDictionaryCreateMutable(nullptr,0,&kCFTypeDictionaryKeyCallBacks,&kCFTypeDictionaryValueCallBacks);
    const std::array<std::pair<CFStringRef,int>,4> keys{{
      {CFSTR(kIOHIDVendorIDKey),0x2888},{CFSTR(kIOHIDProductIDKey),0x0503},
      {CFSTR(kIOHIDDeviceUsagePageKey),1},{CFSTR(kIOHIDDeviceUsageKey),4}}};
    for(const auto& [key,value]:keys){auto number=CFNumberCreate(nullptr,kCFNumberIntType,&value);CFDictionarySetValue(match,key,number);CFRelease(number);}
    IOHIDManagerSetDeviceMatching(manager,match);CFRelease(match);
    IOHIDManagerRegisterDeviceMatchingCallback(manager,matched,this);
    IOHIDManagerRegisterDeviceRemovalCallback(manager,removed,this);
    IOHIDManagerRegisterInputReportWithTimeStampCallback(manager,input,this);
    loop=CFRunLoopGetCurrent();CFRetain(loop);
    IOHIDManagerScheduleWithRunLoop(manager,loop,run_mode());
    const auto status=IOHIDManagerOpen(manager,kIOHIDOptionsTypeNone);
    opened=status==kIOReturnSuccess;
    if(!opened){char message[128];std::snprintf(message,sizeof(message),"V5 USB input unavailable (macOS HID error 0x%08x)",unsigned(status));error=message;}
  }
  ~Impl() {
    IOHIDManagerUnscheduleFromRunLoop(manager,loop,run_mode());
    IOHIDManagerClose(manager,kIOHIDOptionsTypeNone);CFRelease(manager);CFRelease(loop);
  }
};
V5UsbInput::V5UsbInput():impl_(std::make_unique<Impl>()){}
V5UsbInput::~V5UsbInput()=default;
V5Frame V5UsbInput::poll() {
  if(!impl_->opened)return {};
  // Drain pending input without waiting or starving the renderer.
  for(int n=0;n<32;++n)if(CFRunLoopRunInMode(run_mode(),0,true)!=kCFRunLoopRunHandledSource)break;
  return impl_->receiver.state(mach_seconds(mach_absolute_time()));
}
bool V5UsbInput::device_present() const {return !impl_->devices.empty();}
std::string V5UsbInput::error() const {return impl_->error;}
std::uint64_t V5UsbInput::reports() const {return impl_->receiver.reports();}
std::array<std::uint8_t,8> V5UsbInput::last_report() const {return impl_->receiver.last_report();}
}
