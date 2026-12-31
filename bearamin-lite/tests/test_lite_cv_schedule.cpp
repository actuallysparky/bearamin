#include "../firmware/common/lite_cv_schedule.h"
#include <cassert>
int main(){using lite_schedule::Periodic;
 Periodic cv(4000),display(33333);
 assert(cv.due(0));assert(display.due(0));assert(!cv.due(3999));assert(cv.due(4000));assert(!display.due(4000));
 assert(cv.due(8500));assert(!cv.due(11999));assert(cv.due(12000)); // late service does not drift phase
 assert(cv.due(25000));assert(cv.missed()==2);assert(!cv.due(25000));assert(cv.due(28000)); // skip missed work, no burst
 assert(!display.due(33332));assert(display.due(33333));assert(!display.due(33333));
 cv.pause();assert(cv.due(1000000));assert(cv.missed()==2);assert(!cv.due(1003999));assert(cv.due(1004000));
 Periodic fast(4000),slow(33333);int cvCount=0,displayCount=0;
 for(uint64_t t=0;t<1000000;t+=1000){cvCount+=fast.due(t);displayCount+=slow.due(t);}
 assert(cvCount==250&&displayCount==30);
}
