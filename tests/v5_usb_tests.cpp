#include "vexsim/v5_usb.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace vexsim;
void require(bool v,const char* why){if(!v)throw std::runtime_error(why);}
int main(){try {
  V5UsbReceiver r;
  std::array<std::uint8_t,8> packet{1,0,0,127,127,127,127,8};
  require(r.consume(packet,1),"neutral USB report accepted");
  auto f=r.state(1);require(f.connected&&f.sticks==std::array<int,4>{}&&f.buttons==0,"centered sticks and released buttons remain neutral");
  packet[3]=0;packet[4]=0;packet[5]=254;packet[6]=254;r.consume(packet,1.01);f=r.state(1.02);
  require(f.sticks==std::array<int,4>{-127,127,127,-127},"USB stick positions convert to VEX polarity and range");
  Controls c;c.wrist_presets=true;c.coupled_intakes=true;
  // Right stick pushed right (+127) is a clockwise turn, which is negative yaw.
  require(v5_axis(f,c.forward)==1&&v5_axis(f,c.strafe)==-1&&v5_axis(f,c.turn)==-1,"USB stick mapping preserves driver profile inversions");
  const std::array<unsigned,12> bits{4,6,5,7,2,0,3,1,12,13,14,15};
  const std::array<V5Button,12> buttons{V5Button::L1,V5Button::L2,V5Button::R1,V5Button::R2,V5Button::Y,V5Button::B,V5Button::X,V5Button::A,V5Button::Up,V5Button::Down,V5Button::Left,V5Button::Right};
  for(size_t i=0;i<bits.size();++i){packet[1]=(1u<<bits[i])&255;packet[2]=(1u<<bits[i])>>8;r.consume(packet,2+i*.01);f=r.state(2+i*.01);require(f.buttons==(1u<<static_cast<unsigned>(buttons[i])),"each observed hardware button maps independently");}
  packet[2]=0;packet[1]=0x54;r.consume(packet,3);auto m=mechanism_command(c,v5_mechanisms(r.state(3),c));
  require(m.wrist_pose==WristPose::MatchLoading&&m.intake==1&&m.gripper==1,"simultaneous L1/L2/Y selects match-loading and both intakes");
  packet[1]=0xa1;r.consume(packet,3.01);m=mechanism_command(c,v5_mechanisms(r.state(3.01),c));
  require(m.lift==0&&m.intake==-1&&m.gripper==-1,"opposing lift commands cancel and B ejects both rollers");
  packet[1]=0;packet[7]=1;r.consume(packet,3.02);f=r.state(3.02);
  require(f.down(V5Button::Up)&&f.down(V5Button::Right)&&!f.down(V5Button::Left),"hat diagonal maps to two directions");
  auto bad=packet;bad[3]=255;require(!r.consume(bad,3.1),"out-of-range USB axes rejected");
  bad=packet;bad[7]=9;require(!r.consume(bad,3.1),"invalid hat rejected");
  bad=packet;bad[0]=2;require(!r.consume(bad,3.1),"unrelated report ID rejected");
  require(!r.consume(std::span(packet).first(7),3.1),"truncated report rejected");
  require(!r.consume(packet,std::numeric_limits<double>::quiet_NaN()),"invalid arrival timestamp rejected");
  require(!r.consume(packet,3),"older queued report cannot replace fresh input");
  require(!r.state(3.23).connected,"invalid reports cannot refresh the USB watchdog");
  packet[7]=8;r.consume(packet,4);r.consume(packet,4.19);
  require(r.state(4.3).connected,"unchanged valid reports keep an idle controller connected");
  require(!r.state(4.4).connected,"stalled USB reports neutralize drive and all buttons");
  r.disconnect();require(!r.state(4.19).connected,"USB removal immediately neutralizes input");
  r.consume(packet,5);require(r.state(5).connected,"fresh reports reconnect after removal");
  require(!r.state(4.9).connected,"clock reversal cannot expose future input");
  std::cout<<"PASS: direct V5 USB reports, observed controls, combinations, bounds, timestamp ordering, heartbeat, watchdog and reconnect\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
