#pragma once

// Wheel target on the split topic target_wheels (robot 3.5.8): hub wheel
// velocities for the body component's wheel domain.
//
// Wire field names: ids, velocities. The robot rejects the whole frame when
// the two arrays differ in length (the composite BodyTarget rejects only its
// wheel half). Empty ids mean "this frame has nothing to say about the
// wheels": the previous target stays and the 500 ms dead man, timed on
// arrival, is not refreshed. The wheels move in the three mode states only
// (MIT / CSP / PP) and are forced to zero velocity in ENABLED and STOP.
//
// A body domain must not be driven through this topic and target_body at the
// same time: each domain is last-write-wins, so mixing the two forms makes
// the sources overwrite each other silently.

#include <cstdint>
#include <vector>

#include "shidou/codec/buffer.h"

namespace shidou::msg {

struct WheelTarget {
    std::vector<uint32_t> ids;       // hub motor IDs (IWS); empty = no wheel target
    std::vector<double> velocities;  // rad/s, index-aligned with ids

    // Only sequences: the message itself aligns to 4.
    static constexpr size_t kCdrAlignment = 4;

    bool Encode(codec::WriteBuffer& out) const;
    bool Decode(codec::ReadCursor& in);

    bool operator==(const WheelTarget& other) const {
        return ids == other.ids && velocities == other.velocities;
    }
};

} // namespace shidou::msg
