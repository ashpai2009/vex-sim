#include "pros/api.hpp"
#include <cstdio>
#include <stdexcept>
#include <string>
// PROS task patterns used by real team libraries, with a trace of what ran when.
// The test runs it twice and requires an identical trace.
namespace {
std::string trace;
void note(const char* what){trace+=std::to_string(pros::millis())+":"+what+" ";}
pros::Mutex shared_lock;
int ticks=0;
struct Library { // A library object whose constructor starts a task, like HoloLib's chassis.
  pros::Task* worker;
  Library():worker(new pros::Task([]{note("global-task");}, "global constructor task")){}
} library;
}
pros::Motor drive[]{pros::Motor(1),pros::Motor(-2),pros::Motor(3),pros::Motor(-4)};
void autonomous() {
  // Mutex contention: the holder delays while holding; the waiter resumes when it gives.
  pros::Task holder([]{
    shared_lock.take(TIMEOUT_MAX);note("holder-took");
    pros::delay(30);
    note("holder-gives");shared_lock.give();
  },"holder");
  pros::delay(10);
  if(shared_lock.take(0))throw std::runtime_error("held mutex was taken without waiting");
  if(shared_lock.take(5))throw std::runtime_error("held mutex was taken before its timeout");
  shared_lock.take(TIMEOUT_MAX);note("main-took");shared_lock.give();
  holder.join();note("joined");

  // A periodic task on delay_until, removed while blocked.
  pros::Task periodic([]{
    std::uint32_t now=pros::millis();
    while(true){++ticks;pros::Task::delay_until(&now,20);}
  },"periodic");
  pros::delay(100);
  periodic.remove();
  const int at_remove=ticks;
  pros::delay(100);
  if(ticks!=at_remove||periodic.get_state()!=pros::E_TASK_STATE_DELETED)
    throw std::runtime_error("removed task kept running");
  trace+="ticks="+std::to_string(ticks)+" ";

  // Notification wakes a waiting task; a timed-out wait returns zero.
  pros::Task waiter([]{
    if(pros::Task::notify_take(true,20)!=0)throw std::runtime_error("notify_take without notify");
    note("wait-timeout");
    pros::Task::notify_take(true,TIMEOUT_MAX);note("notified");
  },"waiter");
  pros::delay(50);waiter.notify();pros::delay(10);

  // A background task drives the motors; the competition task only waits.
  pros::Task driver([]{
    for(int i=0;i<30;++i){for(auto& motor:drive)motor.move_voltage(6000);pros::delay(10);}
    for(auto& motor:drive)motor.brake();
  },"driver");
  driver.join();
  if(drive[0].get_position()<1)throw std::runtime_error("background task did not move the robot");
  note("done");
  std::fprintf(stderr,"TRACE %s\n",trace.c_str());
}
