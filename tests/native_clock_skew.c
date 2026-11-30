// Child-process-only clock fault injection. Does not change the host clock.
#include <sys/time.h>
#include <stdint.h>
static _Thread_local int next_offset_us;
static _Thread_local int calls;
void offline_arm_clock_offset(int us){next_offset_us=us;calls=0;}
int offline_clock_calls(void){return calls;}
static int shifted_gettimeofday(struct timeval *tv, void *tz){
 int result=gettimeofday(tv,tz);
 if(next_offset_us && tv){
  int offset=next_offset_us;next_offset_us=0;calls++;
  tv->tv_usec+=offset;
  while(tv->tv_usec>=1000000){tv->tv_sec++;tv->tv_usec-=1000000;}
  while(tv->tv_usec<0){tv->tv_sec--;tv->tv_usec+=1000000;}
 }
 return result;
}
__attribute__((used)) static struct {const void *replacement,*original;} interpose
__attribute__((section("__DATA,__interpose")))={(const void*)shifted_gettimeofday,(const void*)gettimeofday};
