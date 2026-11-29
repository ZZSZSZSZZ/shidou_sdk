#pragma once

// Body target (composite): hub wheel velocities and a pushrod position in
// one message, independent of the joint target streams.
//
// Wire field names (robot 3.5.8): wheel_ids, wheel_velocities,
// pushrod_id, pushrod_position, pushrod_velocity, pushrod_acceleration. The
// robot also accepts the split topics target_wheels and target_pushrod; this
// SDK publishes both this composite form and those split streams (see
// wheel_target.h and pushrod_target.h). A body domain must not be driven
// through both forms at once - each domain is last-write-wins, so mixing them
// makes the two sources overwrite each other silently.
//
// Arrays are index-aligned: velocities[i] belongs to wheel_ids[i]. A length
// mismatch rejects the wheel half of the frame while the pushrod half still
// applies. Empty wheel arrays mean "this frame has nothing to say about the
// wheels": the previous wheel target stays, the 500 ms dead man is not
// refreshed. pushrod_id = 0 means "no pushrod target in this frame".
//
// Robot-side gating (body component): the wheels move in the
// three mode states only (MIT / CSP / PP) and are forced to zero in ENABLED
// and STOP; they fall back to zero velocity when no message arrives for
// 500 ms (dead man, timed on arrival in the wheel domain, so a non-empty
// wheel list has to be repeated). The pushrod works in ENABLED and the three
// mode states (dropped in STOP) and has no dead man: its target latches and
// the drive's position loop holds it. Body feedback is NOT a separate topic:
// it arrives in joint_states with mixed units distinguished by motor_id
// (pushrod mm, wheels rad and rad/s).

#include <cstdint>
#include <vector>

#include "shidou/codec/buffer.h"

namespace shidou::msg {

struct BodyTarget {
    std::vector<uint32_t> wheel_ids;  // hub motor IDs (IWS); empty = no wheel target
    std::vector<double> velocities;   // rad/s (wire: wheel_velocities)

    uint32_t pushrod_id = 0;    // 0 = no pushrod target in this frame
    double position = 0.0;      // mm (wire: pushrod_position)
    double velocity = 0.0;      // mm/s, profile velocity (wire: pushrod_velocity)
    double acceleration = 0.0;  // mm/s^2 (wire: pushrod_acceleration)

    // The sequences align to 4; the direct float64 members make the struct
    // itself 8-aligned (as for GetStateResponse).
    static constexpr size_t kCdrAlignment = 8;

    bool Encode(codec::WriteBuffer& out) const;
    bool Decode(codec::ReadCursor& in);

    bool operator==(const BodyTarget& other) const {
        return wheel_ids == other.wheel_ids && velocities == other.velocities &&
               pushrod_id == other.pushrod_id && position == other.position &&
               velocity == other.velocity && acceleration == other.acceleration;
    }
};

} // namespace shidou::msg
