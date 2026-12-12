#include "video_frame_cadence.h"
#include <cassert>

int main() {
  for (int rate : {30, 60, 90}) {
    for (int phase : {0,1}) {
      minirtc::VideoFrameCadence gate;
      for (int i=0; i<rate*10; ++i) {
        const int64_t at=1000000 + 1000000LL*i/rate + (i%2 == phase ? 750 : 0);
        assert(gate.Accept(at,rate));
        assert(!gate.Accept(at,rate));
      }
      assert(gate.Accept(30000000,rate));
      assert(!gate.Accept(30000001,rate));
      assert(!gate.Accept(30000002,rate==90?60:90));
      assert(gate.Accept(30040000,rate==90?60:90));
    }
    minirtc::VideoFrameCadence gate;
    int sent=0;
    for (int i=0;i<1200;++i)
      sent+=gate.Accept(1000000+1000000LL*i/120,rate);
    assert(sent>=10*rate-1 && sent<=10*rate+1);
  }
}
