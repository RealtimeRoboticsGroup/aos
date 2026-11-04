#include "aos/network/sctp_statistics.h"

#ifdef __linux__
// linux/sctp.h needs the socket types declared first.
// clang-format off
#include <arpa/inet.h>
#include <sys/socket.h>
#include <linux/sctp.h>
// clang-format on

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <limits>

#include "absl/log/absl_log.h"
#endif

namespace aos::message_bridge {

#ifdef __linux__
namespace {

uint32_t Saturate(uint64_t value) {
  return static_cast<uint32_t>(
      std::min<uint64_t>(value, std::numeric_limits<uint32_t>::max()));
}

}  // namespace

flatbuffers::Offset<SctpAssociationStatistics> PackSctpAssociationStatistics(
    flatbuffers::FlatBufferBuilder *fbb, SctpAssociation association) {
  const int fd = association.fd;
  const sctp_assoc_t assoc_id = association.assoc_id;
  struct sctp_status status;
  memset(&status, 0, sizeof(status));
  status.sstat_assoc_id = assoc_id;
  socklen_t size = sizeof(status);
  if (getsockopt(fd, IPPROTO_SCTP, SCTP_STATUS, &status, &size) != 0) {
    if (errno != EINVAL) {
      ABSL_PLOG_FIRST_N(WARNING, 1) << "getsockopt(SCTP_STATUS) failed";
    }
    return {};
  }

  struct sctp_assoc_stats stats;
  memset(&stats, 0, sizeof(stats));
  stats.sas_assoc_id = assoc_id;
  size = sizeof(stats);
  if (getsockopt(fd, IPPROTO_SCTP, SCTP_GET_ASSOC_STATS, &stats, &size) != 0) {
    if (errno != EINVAL) {
      ABSL_PLOG_FIRST_N(WARNING, 1)
          << "getsockopt(SCTP_GET_ASSOC_STATS) failed";
    }
    return {};
  }

  SctpAssociationStatistics::Builder builder(*fbb);
  builder.add_peer_receive_window_bytes(status.sstat_rwnd);
  builder.add_unacknowledged_chunks(status.sstat_unackdata);
  builder.add_unsent_chunks(status.sstat_penddata);
  builder.add_congestion_window_bytes(status.sstat_primary.spinfo_cwnd);
  builder.add_smoothed_round_trip_time_ms(status.sstat_primary.spinfo_srtt);
  builder.add_retransmission_timeout_ms(status.sstat_primary.spinfo_rto);
  builder.add_max_retransmission_timeout_ms(Saturate(stats.sas_maxrto));
  builder.add_retransmitted_chunks(Saturate(stats.sas_rtxchunks));
  builder.add_gap_ack_blocks_received(Saturate(stats.sas_gapcnt));
  builder.add_too_far_ahead_chunks_dropped(Saturate(stats.sas_outofseqtsns));
  builder.add_duplicate_chunks_received(Saturate(stats.sas_idupchunks));
  builder.add_packets_sent(Saturate(stats.sas_opackets));
  builder.add_packets_received(Saturate(stats.sas_ipackets));
  return builder.Finish();
}
#else
flatbuffers::Offset<SctpAssociationStatistics> PackSctpAssociationStatistics(
    flatbuffers::FlatBufferBuilder *, SctpAssociation) {
  return {};
}
#endif

}  // namespace aos::message_bridge
