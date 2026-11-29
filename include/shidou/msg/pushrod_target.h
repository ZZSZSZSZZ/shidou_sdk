#pragma once

// Pushrod position target on the split topic target_pushrod (robot 3.5.8):
// a profile position for the body component's pushrod.
//
// Wire field names: id, position, velocity, acceleration. id = 0 (or an ID
// that does not match the configured pushrod) means "no statement this
// frame". Unlike the wheels there is no dead man: the target latches and the
// drive's position loop holds it. It applies in ENABLED and the three mode
// states and is dropped in STOP.
//
// A body domain must not be driven through this topic and target_body at the
// same time: each domain is last-write-wins, so mixing the two forms makes
// the sources overwrite each other silently.

#include <cstdint>

#include "shidou/codec/buffer.h"

namespace shidou::msg {

struct PushrodTarget {
    uint32_t id = 0;            // 0 = no pushrod target in this frame
    double position = 0.0;      // mm, clamped to the configured soft limits
    double velocity = 0.0;      // mm/s, profile velocity
    double acceleration = 0.0;  // mm/s^2

    // position is the first 8-byte member, so a frame whose id is followed by
    // position carries the CDR pad between them (see the codec).
    static constexpr size_t kCdrAlignment = 8;

    bool Encode(codec::WriteBuffer& out) const;
    bool Decode(codec::ReadCursor& in);

    bool operator==(const PushrodTarget& other) const {
        return id == other.id && position == other.position && velocity == other.velocity &&
               acceleration == other.acceleration;
    }
};

} // namespace shidou::msg
