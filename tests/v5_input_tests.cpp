#include "vexsim/v5_input.hpp"
#include <iostream>
#include <stdexcept>
#include <unistd.h>
#include <util.h>
using namespace vexsim;
void require(bool v,const char* why){if(!v)throw std::runtime_error(why);}
int main(){try {
  V5Receiver receiver;receiver.consume("log text\nVEXSIM1 1 1 0 127 64 0 ",1);
  require(!receiver.state(1).connected,"partial lines do not drive");
  receiver.consume("19\r\n",1.01);auto frame=receiver.state(1.02);
  require(frame.connected&&frame.sticks[1]==127,"fragmented serial input reconstructs a frame");
  Controls c;c.wrist_presets=true;c.coupled_intakes=true;
  auto command=mechanism_command(c,v5_mechanisms(frame,c));
  require(command.wrist_pose==WristPose::MatchLoading&&command.intake==1&&command.gripper==1,"real V5 bit mapping selects combination and Y");
  require(v5_axis(frame,c.forward)==1,"VEX forward stick uses the profile shaping convention");
  receiver.consume("VEXSIM1 1 1 0 0 0 0 0\n",1.1);
  require(!receiver.state(1.22).connected,"repeated sequences never refresh the watchdog");
  receiver.consume("VEXSIM1 0 1 -127 -127 0 0 32\n",1.3);frame=receiver.state(1.31);
  require(frame.connected&&frame.sticks[0]==-127,"firmware restarts reconnect after timeout");
  require(mechanism_command(c,v5_mechanisms(frame,c)).intake==-1,"B ejects both mechanisms");
  receiver.consume("VEXSIM1 1 1 128 0 0 0 0\nVEXSIM1 1 1 0 0 0 0 4096\n",1.32);
  require(receiver.state(1.33).sticks[0]==-127,"out-of-range input cannot replace a valid frame");
  receiver.consume("VEXSIM1 1 0 127 127 127 127 4095\n",1.34);
  require(!receiver.state(1.35).connected,"controller disconnect neutralizes every axis and button");
  receiver.consume(std::string(200,'x')+"\nVEXSIM1 2 1 0 0 0 0 0\n",1.36);
  require(receiver.state(1.37).connected,"bounded receiver recovers after oversized log lines");
  int master=-1,slave=-1;char name[256]{};
  require(openpty(&master,&slave,name,nullptr,nullptr)==0,"pseudo serial port opens");close(slave);
  {V5SerialInput serial(name);const std::string packet="VEXSIM1 100 1 0 100 0 0 4\n";
    require(write(master,packet.data(),packet.size())==static_cast<ssize_t>(packet.size()),"serial packet writes");
    frame=serial.poll(2);require(frame.connected&&v5_button(frame,"r1"),"actual tty transport receives R1");
    require(!serial.poll(2.21).connected,"transport watchdog stops stale input");}
  close(master);
  std::cout<<"PASS: V5 serial transport, partial/noisy input, button combinations, ranges, sequence ordering and watchdog\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
