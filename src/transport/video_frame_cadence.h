/*
 * @Author: DI JUNKUN
 * @Date: 2026-09-24
 * Copyright (c) 2026 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _VIDEO_FRAME_CADENCE_H_
#define _VIDEO_FRAME_CADENCE_H_

#include <algorithm>
#include <cstdint>

namespace minirtc {

// Per-stream capture admission. Keep phase across small capture jitter, but
// do not accumulate a burst of overdue frames after capture pauses.
class VideoFrameCadence {
 public:
  bool Accept(int64_t now_us, int frame_rate) {
    if (frame_rate < 1) return false;
    const int64_t interval_us = 1000000 / frame_rate;
    // Downstream safety ceiling. Absorb upstream phase error, but retain
    // the accumulated deadline so early callbacks never raise the mean rate.
    if (frame_rate != rate_ || now_us < last_us_) next_frame_us_ = 0;
    rate_ = frame_rate;
    last_us_ = now_us;
    if (now_us + interval_us / 2 < next_frame_us_) return false;
    next_frame_us_ =
        next_frame_us_ == 0
            ? now_us + interval_us
            : std::max(next_frame_us_ + interval_us, now_us + interval_us * 3 / 4);
    return true;
  }

 private:
  int rate_ = 0;
  int64_t last_us_ = 0;
  int64_t next_frame_us_ = 0;
};

}  // namespace minirtc

#endif