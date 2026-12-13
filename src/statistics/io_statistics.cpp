#include "io_statistics.h"

#include <cmath>
#include <limits>

#include "log.h"

#define STATISTICAL_PERIOD 1000
#define RTP_SEQ_NUM_MAX 65535

namespace minirtc {

IOStatistics::IOStatistics(
    std::function<void(const NetTrafficStats&)> io_report_callback)
    : io_report_callback_(io_report_callback) {
  interval_ = STATISTICAL_PERIOD;
}

IOStatistics::~IOStatistics() { Stop(); }

void IOStatistics::RecordRtt(double rtt_ms) {
  if (!std::isfinite(rtt_ms) || rtt_ms < 0 || rtt_ms > 2000) return;
  std::lock_guard lock(rtt_mutex_);
  rtt_total_ms_ += rtt_ms;
  ++rtt_sample_count_;
}

std::optional<double> IOStatistics::TakeRttMs() {
  std::lock_guard lock(rtt_mutex_);
  const auto average = rtt_sample_count_ != 0
                           ? std::optional<double>(rtt_total_ms_ /
                                                   rtt_sample_count_)
                           : std::nullopt;
  rtt_total_ms_ = 0;
  rtt_sample_count_ = 0;
  return average;
}

void IOStatistics::Process() {
  while (running_) {
    std::unique_lock<std::mutex> lock(mtx_);
    cond_var_.wait_for(lock, std::chrono::milliseconds(interval_),
                       [this] { return !running_; });

    video_inbound_bitrate_ = video_inbound_bytes_.exchange(0) * 1000 * 8 / interval_;
    video_outbound_bitrate_ =
        video_outbound_bytes_.exchange(0) * 1000 * 8 / interval_;
    audio_inbound_bitrate_ = audio_inbound_bytes_.exchange(0) * 1000 * 8 / interval_;
    audio_outbound_bitrate_ =
        audio_outbound_bytes_.exchange(0) * 1000 * 8 / interval_;
    data_inbound_bitrate_ = data_inbound_bytes_.exchange(0) * 1000 * 8 / interval_;
    data_outbound_bitrate_ = data_outbound_bytes_.exchange(0) * 1000 * 8 / interval_;
    total_inbound_bitrate_ =
        video_inbound_bitrate_ + audio_inbound_bitrate_ + data_inbound_bitrate_;
    total_outbound_bitrate_ = video_outbound_bitrate_ +
                              audio_outbound_bitrate_ + data_outbound_bitrate_;

    // Compute per-stream loss using exact mod-65536 RTP sequence deltas.
    const uint32_t video_loss_cnt = video_rtp_pkt_loss_cnt_.exchange(0);
    const uint32_t audio_loss_cnt = audio_rtp_pkt_loss_cnt_.exchange(0);

    expected_video_inbound_rtp_pkt_cnt_ = 0;
    video_rtp_pkt_loss_rate_ = 0.0f;
    if (video_seq_initialized_.load(std::memory_order_acquire)) {
      current_period_last_received_video_rtp_pkt_seq_ =
          last_received_video_rtp_pkt_seq_.load(std::memory_order_relaxed);
      if (has_previous_video_period_seq_) {
        const uint16_t delta = static_cast<uint16_t>(
            current_period_last_received_video_rtp_pkt_seq_ -
            previous_period_last_received_video_rtp_pkt_seq_);
        if (delta > 0 && delta < 32768) {
          expected_video_inbound_rtp_pkt_cnt_ = delta;
          video_rtp_pkt_loss_rate_ = static_cast<float>(video_loss_cnt) /
                                     static_cast<float>(delta);
          if (video_rtp_pkt_loss_rate_ > 1.0f) {
            video_rtp_pkt_loss_rate_ = 1.0f;
          }
        }
      }
      previous_period_last_received_video_rtp_pkt_seq_ =
          current_period_last_received_video_rtp_pkt_seq_;
      has_previous_video_period_seq_ = true;
    }

    expected_audio_inbound_rtp_pkt_cnt_ = 0;
    audio_rtp_pkt_loss_rate_ = 0.0f;
    if (audio_seq_initialized_.load(std::memory_order_acquire)) {
      current_period_last_received_audio_rtp_pkt_seq_ =
          last_received_audio_rtp_pkt_seq_.load(std::memory_order_relaxed);
      if (has_previous_audio_period_seq_) {
        const uint16_t delta = static_cast<uint16_t>(
            current_period_last_received_audio_rtp_pkt_seq_ -
            previous_period_last_received_audio_rtp_pkt_seq_);
        if (delta > 0 && delta < 32768) {
          expected_audio_inbound_rtp_pkt_cnt_ = delta;
          audio_rtp_pkt_loss_rate_ = static_cast<float>(audio_loss_cnt) /
                                     static_cast<float>(delta);
          if (audio_rtp_pkt_loss_rate_ > 1.0f) {
            audio_rtp_pkt_loss_rate_ = 1.0f;
          }
        }
      }
      previous_period_last_received_audio_rtp_pkt_seq_ =
          current_period_last_received_audio_rtp_pkt_seq_;
      has_previous_audio_period_seq_ = true;
    }

    expected_data_inbound_rtp_pkt_cnt_ = 0;
    uint32_t data_loss_cnt = 0;
    data_rtp_pkt_loss_rate_ = 0.0f;
    {
      std::lock_guard<std::mutex> data_lock(data_loss_mutex_);
      for (auto& entry : data_ssrc_states_) {
        DataSsrcLossState& state = entry.second;
        const uint32_t ssrc_loss = state.loss_cnt;
        state.loss_cnt = 0;
        if (state.has_prev_period_seq) {
          const uint16_t delta =
              static_cast<uint16_t>(state.last_seq - state.prev_period_seq);
          if (delta > 0 && delta < 32768) {
            expected_data_inbound_rtp_pkt_cnt_ += static_cast<uint32_t>(delta);
            data_loss_cnt += ssrc_loss;
          }
        }
        state.prev_period_seq = state.last_seq;
        state.has_prev_period_seq = true;
      }
    }
    if (expected_data_inbound_rtp_pkt_cnt_ > 0) {
      data_rtp_pkt_loss_rate_ =
          static_cast<float>(data_loss_cnt) /
          static_cast<float>(expected_data_inbound_rtp_pkt_cnt_);
      if (data_rtp_pkt_loss_rate_ > 1.0f) {
        data_rtp_pkt_loss_rate_ = 1.0f;
      }
    }

    if (io_report_callback_) {
      NetTrafficStats net_traffic_stats;
      net_traffic_stats.video_inbound_stats.bitrate = video_inbound_bitrate_;
      net_traffic_stats.video_inbound_stats.rtp_packet_count =
          video_inbound_rtp_pkt_cnt_.load();
      net_traffic_stats.video_inbound_stats.loss_rate =
          video_rtp_pkt_loss_rate_;

      net_traffic_stats.video_outbound_stats.bitrate = video_outbound_bitrate_;
      net_traffic_stats.video_outbound_stats.rtp_packet_count =
          video_outbound_rtp_pkt_cnt_.load();

      net_traffic_stats.audio_inbound_stats.bitrate = audio_inbound_bitrate_;
      net_traffic_stats.audio_inbound_stats.rtp_packet_count =
          audio_inbound_rtp_pkt_cnt_.load();
      net_traffic_stats.audio_inbound_stats.loss_rate =
          audio_rtp_pkt_loss_rate_;

      net_traffic_stats.audio_outbound_stats.bitrate = audio_outbound_bitrate_;
      net_traffic_stats.audio_outbound_stats.rtp_packet_count =
          audio_outbound_rtp_pkt_cnt_.load();

      net_traffic_stats.data_inbound_stats.bitrate = data_inbound_bitrate_;
      net_traffic_stats.data_inbound_stats.rtp_packet_count =
          data_inbound_rtp_pkt_cnt_.load();
      net_traffic_stats.data_inbound_stats.loss_rate = data_rtp_pkt_loss_rate_;

      net_traffic_stats.data_outbound_stats.bitrate = data_outbound_bitrate_;
      net_traffic_stats.data_outbound_stats.rtp_packet_count =
          data_outbound_rtp_pkt_cnt_.load();

      net_traffic_stats.total_inbound_stats.bitrate = total_inbound_bitrate_;
      const uint32_t total_expected =
          static_cast<uint32_t>(expected_video_inbound_rtp_pkt_cnt_) +
          static_cast<uint32_t>(expected_audio_inbound_rtp_pkt_cnt_) +
          static_cast<uint32_t>(expected_data_inbound_rtp_pkt_cnt_);
      const uint32_t total_loss =
          (expected_video_inbound_rtp_pkt_cnt_ > 0 ? video_loss_cnt : 0u) +
          (expected_audio_inbound_rtp_pkt_cnt_ > 0 ? audio_loss_cnt : 0u) +
          (expected_data_inbound_rtp_pkt_cnt_ > 0 ? data_loss_cnt : 0u);
      float total_loss_rate = total_expected > 0
                                  ? static_cast<float>(total_loss) /
                                        static_cast<float>(total_expected)
                                  : 0.0f;
      if (total_loss_rate > 1.0f) {
        total_loss_rate = 1.0f;
      }
      net_traffic_stats.total_inbound_stats.loss_rate = total_loss_rate;
      net_traffic_stats.total_inbound_stats.rtp_packet_count =
          net_traffic_stats.video_inbound_stats.rtp_packet_count +
          net_traffic_stats.audio_inbound_stats.rtp_packet_count +
          net_traffic_stats.data_inbound_stats.rtp_packet_count;

      net_traffic_stats.total_outbound_stats.bitrate = total_outbound_bitrate_;
      net_traffic_stats.total_outbound_stats.rtp_packet_count =
          net_traffic_stats.video_outbound_stats.rtp_packet_count +
          net_traffic_stats.audio_outbound_stats.rtp_packet_count +
          net_traffic_stats.data_outbound_stats.rtp_packet_count;

      io_report_callback_(net_traffic_stats);
    }
  }
}

void IOStatistics::Start() {
  if (!running_) {
    running_ = true;
    statistics_thread_ = std::thread(&IOStatistics::Process, this);
  }
}

void IOStatistics::Stop() {
  running_ = false;
  cond_var_.notify_one();
  if (statistics_thread_.joinable()) {
    statistics_thread_.join();
  }
}

void IOStatistics::UpdateVideoInboundBytes(uint32_t bytes) {
  video_inbound_bytes_ += bytes;
}

void IOStatistics::UpdateVideoOutboundBytes(uint32_t bytes) {
  video_outbound_bytes_ += bytes;
}

void IOStatistics::UpdateVideoPacketLossCount(uint16_t seq_num) {
  const uint16_t HALF_SEQ_RANGE =
      (std::numeric_limits<uint16_t>::max() / 2) + 1;  // 32768
  uint16_t last_v_seq = last_received_video_rtp_pkt_seq_.load();

  if (!video_seq_initialized_.load(std::memory_order_acquire)) {
    last_received_video_rtp_pkt_seq_.store(seq_num, std::memory_order_relaxed);
    video_seq_initialized_.store(true, std::memory_order_release);
    return;
  }

  uint16_t diff = seq_num - last_v_seq;
  if (diff == 0) {
    return;
  } else if (diff < HALF_SEQ_RANGE) {
    if (diff > 1) {
      video_rtp_pkt_loss_cnt_ += diff - 1;
    }
    last_received_video_rtp_pkt_seq_.store(seq_num);
  } else {
    if (video_rtp_pkt_loss_cnt_ > 0) {
      video_rtp_pkt_loss_cnt_--;
    }
  }
}

void IOStatistics::UpdateAudioInboundBytes(uint32_t bytes) {
  audio_inbound_bytes_ += bytes;
}

void IOStatistics::UpdateAudioOutboundBytes(uint32_t bytes) {
  audio_outbound_bytes_ += bytes;
}

void IOStatistics::UpdateAudioPacketLossCount(uint16_t seq_num) {
  const uint16_t HALF_SEQ_RANGE =
      (std::numeric_limits<uint16_t>::max() / 2) + 1;  // 32768
  uint16_t last_a_seq = last_received_audio_rtp_pkt_seq_.load();

  if (!audio_seq_initialized_.load(std::memory_order_acquire)) {
    last_received_audio_rtp_pkt_seq_.store(seq_num, std::memory_order_relaxed);
    audio_seq_initialized_.store(true, std::memory_order_release);
    return;
  }

  uint16_t diff = seq_num - last_a_seq;
  if (diff == 0) {
    return;
  } else if (diff < HALF_SEQ_RANGE) {
    if (diff > 1) {
      audio_rtp_pkt_loss_cnt_ += diff - 1;
    }
    last_received_audio_rtp_pkt_seq_.store(seq_num);
  } else {
    if (audio_rtp_pkt_loss_cnt_ > 0) {
      audio_rtp_pkt_loss_cnt_--;
    }
  }
}

void IOStatistics::UpdateDataInboundBytes(uint32_t bytes) {
  data_inbound_bytes_ += bytes;
}

void IOStatistics::UpdateDataOutboundBytes(uint32_t bytes) {
  data_outbound_bytes_ += bytes;
}

void IOStatistics::UpdateDataPacketLossCount(uint16_t seq_num) {
  UpdateDataPacketLossCount(0, seq_num);
}

void IOStatistics::UpdateDataPacketLossCount(uint32_t ssrc, uint16_t seq_num) {
  constexpr uint16_t kHalfSeqRange =
      (std::numeric_limits<uint16_t>::max() / 2) + 1;  // 32768
  constexpr size_t kMaxTrackedDataSsrcs = 64;
  std::lock_guard<std::mutex> lock(data_loss_mutex_);
  auto it = data_ssrc_states_.find(ssrc);
  if (it == data_ssrc_states_.end()) {
    if (data_ssrc_states_.size() >= kMaxTrackedDataSsrcs) {
      return;
    }
    DataSsrcLossState state;
    state.last_seq = seq_num;
    data_ssrc_states_.emplace(ssrc, state);
    return;
  }
  DataSsrcLossState& state = it->second;
  const uint16_t diff = static_cast<uint16_t>(seq_num - state.last_seq);
  if (diff == 0) {
    return;
  } else if (diff < kHalfSeqRange) {
    if (diff > 1) {
      state.loss_cnt += static_cast<uint32_t>(diff - 1);
    }
    state.last_seq = seq_num;
  } else {
    if (state.loss_cnt > 0) {
      --state.loss_cnt;
    }
  }
}

void IOStatistics::IncrementVideoInboundRtpPacketCount() {
  ++video_inbound_rtp_pkt_cnt_;
}

void IOStatistics::IncrementVideoOutboundRtpPacketCount() {
  ++video_outbound_rtp_pkt_cnt_;
}

void IOStatistics::IncrementAudioInboundRtpPacketCount() {
  ++audio_inbound_rtp_pkt_cnt_;
}

void IOStatistics::IncrementAudioOutboundRtpPacketCount() {
  ++audio_outbound_rtp_pkt_cnt_;
}

void IOStatistics::IncrementDataInboundRtpPacketCount() {
  ++data_inbound_rtp_pkt_cnt_;
}

void IOStatistics::IncrementDataOutboundRtpPacketCount() {
  ++data_outbound_rtp_pkt_cnt_;
}
}  // namespace minirtc
