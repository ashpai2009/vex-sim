#include "vexsim/pros_wire.hpp"
#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <poll.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cstring>
#include <cstdio>

namespace {
pid_t child=-1;
int input=-1, output=-1;
std::int32_t run_mode=VEXSIM_RUN_AUTONOMOUS;
vexsim_controller_input controller{};
// Why the team program last stopped answering, for the window's run trace.
char last_error[200]="";
void close_child(bool failed=false){
  if(input>=0){close(input);input=-1;}
  if(output>=0){close(output);output=-1;}
  if(child>0){
    int status=0;pid_t done=0;
    // A program that crashed has usually exited already; give it 50 ms to say how.
    for(int i=0;failed&&i<10&&(done=waitpid(child,&status,WNOHANG))==0;++i)usleep(5000);
    if(done!=child){kill(child,SIGKILL);waitpid(child,&status,0);
      if(failed)std::snprintf(last_error,sizeof last_error,"team program stopped answering (no reply within 2 s) and was stopped");}
    else if(WIFSIGNALED(status))
      std::snprintf(last_error,sizeof last_error,"team program crashed: signal %d (%s)",WTERMSIG(status),strsignal(WTERMSIG(status)));
    else if(WIFEXITED(status))
      std::snprintf(last_error,sizeof last_error,"team program exited with status %d before autonomous() returned",WEXITSTATUS(status));
    child=-1;
  }
}
struct Cleanup{~Cleanup(){close_child();}} cleanup;
bool transfer(int fd,void* buffer,size_t size,bool reading){
  auto* cursor=static_cast<unsigned char*>(buffer);
  while(size){
    pollfd item{fd,static_cast<short>(reading?POLLIN:POLLOUT),0};
    if(poll(&item,1,2000)<=0 || !(item.revents&(reading?POLLIN:POLLOUT)))return false;
    const ssize_t count=reading?read(fd,cursor,size):write(fd,cursor,size);
    if(count<0&&errno==EINTR)continue;
    if(count<=0)return false;
    cursor+=count;size-=static_cast<size_t>(count);
  }
  return true;
}
}
extern "C" int vexsim_auton_abi(){return VEXSIM_AUTON_ABI_VERSION;}
// The team program decides whether it has opcontrol(); it reports a missing
// entry point as a failure on the first step.
extern "C" int vexsim_program_mode(std::int32_t mode){
  if(mode!=VEXSIM_RUN_AUTONOMOUS&&mode!=VEXSIM_RUN_DRIVER)return -1;
  run_mode=mode;controller={};return 0;
}
extern "C" void vexsim_controller_update(const vexsim_controller_input* input){controller=input?*input:vexsim_controller_input{};}
// Optional plug-in extension: a sentence on the last failure, empty when none.
extern "C" const char* vexsim_auton_error(){return last_error;}
extern "C" int vexsim_auton_reset(const vexsim_auton_state*){
  close_child();last_error[0]=0;
  // A team program can exit between polling and writing; never let SIGPIPE end the GUI.
  signal(SIGPIPE,SIG_IGN);
  const char* executable=std::getenv("VEXSIM_PROS_EXECUTABLE");
  if(!executable||access(executable,X_OK)!=0)return -1;
  int to_child[2],from_child[2];
  if(pipe(to_child)!=0)return -1;
  if(pipe(from_child)!=0){close(to_child[0]);close(to_child[1]);return -1;}
  child=fork();
  if(child<0){close(to_child[0]);close(to_child[1]);close(from_child[0]);close(from_child[1]);return -1;}
  if(child==0){
    dup2(to_child[0],STDIN_FILENO);dup2(from_child[1],STDOUT_FILENO);
    close(to_child[0]);close(to_child[1]);close(from_child[0]);close(from_child[1]);
    execl(executable,executable,static_cast<char*>(nullptr));
    _exit(127);
  }
  close(to_child[0]);close(from_child[1]);input=to_child[1];output=from_child[0];
  return 0;
}
extern "C" int vexsim_auton_step(const vexsim_auton_state* state,double dt_s,vexsim_auton_command* command){
  if(child<=0||!state||!command)return -1;
  vexsim::pros_wire::Frame frame{};frame.sensors=*state;frame.dt_s=dt_s;
  frame.mode=run_mode;frame.controller=run_mode==VEXSIM_RUN_DRIVER?controller:vexsim_controller_input{};
  if(!transfer(input,&frame,sizeof(frame),false)){close_child(true);return -1;}
  vexsim::pros_wire::Reply reply{};
  if(!transfer(output,&reply,sizeof(reply),true)||reply.tag!=vexsim::pros_wire::magic){close_child(true);return -1;}
  if(reply.status==1)*command=reply.command;
  else close_child();
  return reply.status;
}
