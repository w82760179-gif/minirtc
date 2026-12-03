#include "rtp_packetizer_av1.h"

#include <algorithm>

#include "obu_parser.h"

namespace minirtc {
namespace {
using namespace obu;
}  // namespace

RtpPacketizerAv1::RtpPacketizerAv1(uint32_t ssrc)
    : version_(kRtpVersion),
      has_padding_(false),
      has_extension_(false),
      csrc_count_(0),
      marker_(false),
      payload_type_(rtp::PAYLOAD_TYPE::AV1),
      sequence_number_(0),
      timestamp_(0),
      ssrc_(ssrc),
      profile_(0),
      extension_profile_(0),
      extension_len_(0),
      extension_data_(nullptr) {}

RtpPacketizerAv1::~RtpPacketizerAv1() {}

std::vector<std::unique_ptr<RtpPacket>> RtpPacketizerAv1::Build(
    uint8_t* payload, uint32_t payload_size, uint32_t rtp_timestamp,
    bool use_rtp_packet_to_send) {
  std::lock_guard<std::mutex> lock(packetizer_mutex_);
  std::vector<std::unique_ptr<RtpPacket>> rtp_packets;
  std::vector<Obu> obus = ParseObus(payload, payload_size);
  has_padding_ = false;
  has_extension_ = HasAbsoluteSendTimeExtension();

  auto BuildRtpHeader = [&](bool marker) {
    rtp_packet_frame_.clear();
    rtp_packet_frame_.push_back((kRtpVersion << 6) | (0 << 5) |
                                (has_extension_ << 4) | 0);  // V, P, X, CC
    rtp_packet_frame_.push_back((marker << 7) |
                                rtp::PAYLOAD_TYPE(payload_type_));
    rtp_packet_frame_.push_back((sequence_number_ >> 8) & 0xFF);
    rtp_packet_frame_.push_back(sequence_number_ & 0xFF);
    rtp_packet_frame_.push_back((rtp_timestamp >> 24) & 0xFF);
    rtp_packet_frame_.push_back((rtp_timestamp >> 16) & 0xFF);
    rtp_packet_frame_.push_back((rtp_timestamp >> 8) & 0xFF);
    rtp_packet_frame_.push_back(rtp_timestamp & 0xFF);
    rtp_packet_frame_.push_back((ssrc_ >> 24) & 0xFF);
    rtp_packet_frame_.push_back((ssrc_ >> 16) & 0xFF);
    rtp_packet_frame_.push_back((ssrc_ >> 8) & 0xFF);
    rtp_packet_frame_.push_back(ssrc_ & 0xFF);
  };

  auto AppendCsrcsAndExtensions = [&]() {
    for (uint32_t i = 0; i < csrc_count_ && i < csrcs_.size(); ++i) {
      rtp_packet_frame_.push_back((csrcs_[i] >> 24) & 0xFF);
      rtp_packet_frame_.push_back((csrcs_[i] >> 16) & 0xFF);
      rtp_packet_frame_.push_back((csrcs_[i] >> 8) & 0xFF);
      rtp_packet_frame_.push_back(csrcs_[i] & 0xFF);
    }
    if (has_extension_) {
      AppendAbsoluteSendTimeExtension(rtp_packet_frame_);
    }
  };

  auto CreateAndPushRtpPacket = [&](const uint8_t* data, size_t size) {
    if (use_rtp_packet_to_send) {
      auto pkt = std::make_unique<webrtc::RtpPacketToSend>();
      pkt->Build(data, size);
      rtp_packets.emplace_back(std::move(pkt));
    } else {
      auto pkt = std::make_unique<RtpPacket>();
      pkt->Build(data, size);
      rtp_packets.emplace_back(std::move(pkt));
    }
  };

  for (size_t i = 0; i < obus.size(); ++i) {
    const auto& obu = obus[i];
    if (obu.size <= max_payload_size_) {
      ++sequence_number_;
      bool is_last = (i == (obus.size() - 1));
      int z = (i > 0) ? 1 : 0;
      int y = (!is_last) ? 1 : 0;
      int w = 1;
      // The receiver needs an explicit recovery point. A sequence-header OBU
      // alone is not a reliable keyframe signal, so mark the first packet from
      // the encoder-declared keyframe instead.
      int n = (current_frame_is_key_frame_ && i == 0) ? 1 : 0;
      SetAv1AggrHeader(z, y, w, n);

      BuildRtpHeader(is_last);
      AppendCsrcsAndExtensions();
      rtp_packet_frame_.push_back(av1_aggr_header_);
      rtp_packet_frame_.insert(rtp_packet_frame_.end(), obu.payload.begin(),
                               obu.payload.end());

      CreateAndPushRtpPacket(rtp_packet_frame_.data(),
                             rtp_packet_frame_.size());
    } else {
      size_t packet_num =
          (obu.size + max_payload_size_ - 1) / max_payload_size_;

      for (size_t j = 0; j < packet_num; ++j) {
        ++sequence_number_;
        bool is_last = (i == (obus.size() - 1)) && (j == (packet_num - 1));
        size_t offset = j * max_payload_size_;
        size_t size =
            j == (packet_num - 1) ? (obu.size - offset) : max_payload_size_;

        int z = (i > 0 || j > 0) ? 1 : 0;
        int y = (!is_last) ? 1 : 0;
        int w = 1;
        int n =
            (current_frame_is_key_frame_ && i == 0 && j == 0) ? 1 : 0;
        SetAv1AggrHeader(z, y, w, n);

        BuildRtpHeader(is_last);
        AppendCsrcsAndExtensions();
        rtp_packet_frame_.push_back(av1_aggr_header_);
        rtp_packet_frame_.insert(rtp_packet_frame_.end(),
                                 obu.payload.begin() + offset,
                                 obu.payload.begin() + offset + size);

        CreateAndPushRtpPacket(rtp_packet_frame_.data(),
                               rtp_packet_frame_.size());
      }
    }
  }

  return rtp_packets;
}

std::vector<std::unique_ptr<RtpPacket>> RtpPacketizerAv1::BuildPadding(
    uint32_t payload_size, uint32_t rtp_timestamp,
    bool use_rtp_packet_to_send) {
  std::lock_guard<std::mutex> lock(packetizer_mutex_);
  std::vector<std::unique_ptr<RtpPacket>> rtp_packets;

  // The RTP padding count is an 8-bit field. Keep one standards-compliant
  // padding byte at the end and carry the rest as probe payload under the
  // dedicated AV1 padding payload type (AV1 - 1), matching RtpPacketizerH264
  // and RtpVideoReceiver::InsertMediaPacket.
  constexpr uint8_t kRtpPaddingSize = 1;
  uint32_t remaining_size = payload_size;
  while (remaining_size > 0) {
    uint32_t packet_data_size =
        std::min<uint32_t>(remaining_size, max_payload_size_);

    version_ = kRtpVersion;
    has_padding_ = true;
    has_extension_ = HasAbsoluteSendTimeExtension();
    csrc_count_ = 0;
    marker_ = false;
    uint8_t payload_type =
        static_cast<uint8_t>(rtp::PAYLOAD_TYPE(payload_type_ - 1));
    sequence_number_++;
    timestamp_ = rtp_timestamp;

    rtp_packet_frame_.clear();
    rtp_packet_frame_.push_back(static_cast<uint8_t>(
        (version_ << 6) | (static_cast<uint8_t>(has_padding_) << 5) |
        (static_cast<uint8_t>(has_extension_) << 4) | csrc_count_));
    rtp_packet_frame_.push_back(static_cast<uint8_t>(
        (static_cast<uint8_t>(marker_) << 7) | payload_type));
    rtp_packet_frame_.push_back(
        static_cast<uint8_t>((sequence_number_ >> 8) & 0xFF));
    rtp_packet_frame_.push_back(static_cast<uint8_t>(sequence_number_ & 0xFF));
    rtp_packet_frame_.push_back(
        static_cast<uint8_t>((timestamp_ >> 24) & 0xFF));
    rtp_packet_frame_.push_back(
        static_cast<uint8_t>((timestamp_ >> 16) & 0xFF));
    rtp_packet_frame_.push_back(static_cast<uint8_t>((timestamp_ >> 8) & 0xFF));
    rtp_packet_frame_.push_back(static_cast<uint8_t>(timestamp_ & 0xFF));
    rtp_packet_frame_.push_back(static_cast<uint8_t>((ssrc_ >> 24) & 0xFF));
    rtp_packet_frame_.push_back(static_cast<uint8_t>((ssrc_ >> 16) & 0xFF));
    rtp_packet_frame_.push_back(static_cast<uint8_t>((ssrc_ >> 8) & 0xFF));
    rtp_packet_frame_.push_back(static_cast<uint8_t>(ssrc_ & 0xFF));

    for (uint32_t index = 0; index < csrc_count_ && index < csrcs_.size();
         index++) {
      rtp_packet_frame_.push_back(
          static_cast<uint8_t>((csrcs_[index] >> 24) & 0xFF));
      rtp_packet_frame_.push_back(
          static_cast<uint8_t>((csrcs_[index] >> 16) & 0xFF));
      rtp_packet_frame_.push_back(
          static_cast<uint8_t>((csrcs_[index] >> 8) & 0xFF));
      rtp_packet_frame_.push_back(static_cast<uint8_t>(csrcs_[index] & 0xFF));
    }

    if (has_extension_) {
      AppendAbsoluteSendTimeExtension(rtp_packet_frame_);
    }

    rtp_packet_frame_.insert(rtp_packet_frame_.end(), packet_data_size, 0);
    rtp_packet_frame_.back() = kRtpPaddingSize;

    if (use_rtp_packet_to_send) {
      std::unique_ptr<webrtc::RtpPacketToSend> rtp_packet =
          std::make_unique<webrtc::RtpPacketToSend>();
      if (rtp_packet->Build(rtp_packet_frame_.data(),
                            rtp_packet_frame_.size())) {
        rtp_packets.emplace_back(std::move(rtp_packet));
      }
    } else {
      std::unique_ptr<RtpPacket> rtp_packet = std::make_unique<RtpPacket>();
      if (rtp_packet->Build(rtp_packet_frame_.data(),
                            rtp_packet_frame_.size())) {
        rtp_packets.emplace_back(std::move(rtp_packet));
      }
    }

    remaining_size -= packet_data_size;
  }

  return rtp_packets;
}

}  // namespace minirtc
