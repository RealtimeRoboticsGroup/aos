#ifndef AOS_NETWORK_SCTP_STATISTICS_H_
#define AOS_NETWORK_SCTP_STATISTICS_H_

#include <cstdint>

#include "aos/network/message_bridge_server_generated.h"

namespace aos::message_bridge {

// An association on an SCTP socket.
struct SctpAssociation {
  int fd;
  // sctp_assoc_t, which only exists on Linux.
  int32_t assoc_id;
};

// Packs what the kernel knows about an association.  Returns a null offset if
// the association doesn't exist (anymore), or off Linux.  This also restarts
// the kernel's max_retransmission_timeout_ms period, so each association should
// only be read from one place.
flatbuffers::Offset<SctpAssociationStatistics> PackSctpAssociationStatistics(
    flatbuffers::FlatBufferBuilder *fbb, SctpAssociation association);

}  // namespace aos::message_bridge

#endif  // AOS_NETWORK_SCTP_STATISTICS_H_
