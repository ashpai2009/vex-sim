#include "vexsim/v5_input.hpp"
#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

namespace vexsim {
void V5Receiver::consume(std::string_view bytes,double now) {
  for(char c:bytes) {
    if(c=='\n') {if(!overflow_)accept(now);line_.clear();overflow_=false;}
    else if(c!='\r') {if(line_.size()<128)line_.push_back(c);else overflow_=true;}
  }
}
void V5Receiver::accept(double now) {
  std::istringstream in(line_);in.imbue(std::locale::classic());
  std::string tag,extra;std::uint64_t sequence;int connected;V5Frame frame;
  if(!(in>>tag>>sequence>>connected>>frame.sticks[0]>>frame.sticks[1]>>frame.sticks[2]>>frame.sticks[3]>>frame.buttons) ||
     tag!="VEXSIM1" || sequence>UINT32_MAX || (connected!=0&&connected!=1) || frame.buttons>4095 || (in>>extra))return;
  for(int axis:frame.sticks)if(axis < -127 || axis > 127)return;
  frame.sequence=static_cast<std::uint32_t>(sequence);frame.connected=connected==1;
  if(received_ && now-received_at_<=timeout_s) {
    const std::uint32_t advance=frame.sequence-latest_.sequence;
    if(advance==0 || advance>UINT32_MAX/2)return;
  }
  latest_=frame;received_=true;received_at_=now;
}
V5Frame V5Receiver::state(double now) const {
  if(!received_ || now<received_at_ || now-received_at_>timeout_s || !latest_.connected)return {};
  return latest_;
}
V5SerialInput::V5SerialInput(const std::string& port) {
  fd_=open(port.c_str(),O_RDONLY|O_NOCTTY|O_NONBLOCK);
  if(fd_<0)throw std::runtime_error("Cannot open V5 user port '"+port+"': "+std::strerror(errno));
  auto fail=[&](const char* what){const std::string message=std::string(what)+": "+std::strerror(errno);close(fd_);fd_=-1;throw std::runtime_error(message);};
  struct stat st{};if(fstat(fd_,&st)<0)fail("Cannot inspect V5 serial port");
  if(!S_ISCHR(st.st_mode)||!isatty(fd_)){close(fd_);fd_=-1;throw std::runtime_error("V5 input requires a serial tty, not a regular file");}
  termios settings{};if(tcgetattr(fd_,&settings)<0)fail("Cannot read V5 serial settings");
  cfmakeraw(&settings);settings.c_cflag|=CLOCAL|CREAD;settings.c_cflag&=~CRTSCTS;
  settings.c_cc[VMIN]=0;settings.c_cc[VTIME]=0;
  if(cfsetispeed(&settings,B115200)<0 || cfsetospeed(&settings,B115200)<0 || tcsetattr(fd_,TCSANOW,&settings)<0)fail("Cannot configure V5 serial port");
}
V5SerialInput::~V5SerialInput(){if(fd_>=0)close(fd_);}
V5Frame V5SerialInput::poll(double now) {
  if(fd_<0)return {};
  char bytes[1024];size_t total=0;
  while(total<65536) {
    const ssize_t count=read(fd_,bytes,sizeof(bytes));
    if(count>0){receiver_.consume({bytes,static_cast<size_t>(count)},now);total+=static_cast<size_t>(count);continue;}
    if(count<0 && errno==EINTR)continue;
    if(count<0 && errno!=EAGAIN && errno!=EWOULDBLOCK){close(fd_);fd_=-1;return {};}
    break;
  }
  return receiver_.state(now);
}
double v5_axis(const V5Frame& f,const AxisBinding& binding) {
  if(!f.connected)return 0;
  int axis=-1;double sign=1;
  if(binding.axis=="left_x")axis=0;
  if(binding.axis=="left_y"){axis=1;sign=-1;} // Match GLFW's downward-positive Y convention.
  if(binding.axis=="right_x")axis=2;
  if(binding.axis=="right_y"){axis=3;sign=-1;}
  if(axis<0)return 0;
  return f.sticks[axis]/127.*sign*(binding.invert?-1:1);
}
bool v5_button(const V5Frame& f,const std::string& name) {
  static const std::array<std::string,12> names{"l1","l2","r1","r2","y","b","x","a","up","down","left","right"};
  const auto found=std::find(names.begin(),names.end(),name);
  return found!=names.end() && f.down(static_cast<V5Button>(found-names.begin()));
}
MechanismButtons v5_mechanisms(const V5Frame& f,const Controls& c) {
  return {v5_button(f,c.lift_up),v5_button(f,c.lift_down),v5_button(f,c.claw_up),v5_button(f,c.claw_down),
    v5_button(f,c.intake),v5_button(f,c.eject),v5_button(f,c.grip),v5_button(f,c.release)};
}
}
