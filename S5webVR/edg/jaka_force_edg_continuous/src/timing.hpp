#pragma once
#include "policy.hpp"
#include <chrono>
#include <csignal>
#include <cerrno>
#include <thread>
#include <ctime>
namespace site {
using namespace test1224;
using namespace std;
volatile sig_atomic_t stop_signal=0;
// field driver.cpp 48..66
volatile sig_atomic_t interrupted=0;
void handler(int n){if(n==SIGINT)stop_signal=1;else interrupted=n;}
void check(){verify(!interrupted,"interrupted");}
NS clockNs(clockid_t clock){
 timespec t{};verify(clock_gettime(clock,&t)==0,"clock_failed");return NS(t.tv_sec)*1000000000+t.tv_nsec;
}
NS mono(){return clockNs(CLOCK_MONOTONIC);}
NS wall(){return clockNs(CLOCK_REALTIME);}
void sleepTo(NS due){
 check();
#if defined(__linux__)
 timespec t{time_t(due/1000000000),long(due%1000000000)};
 int rc;do{rc=clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&t,nullptr);}while(rc==EINTR&&!interrupted);
 check();verify(!rc,"sleep_failed");
#else
 this_thread::sleep_for(chrono::nanoseconds(due-mono()));
#endif
 check();
}
}
