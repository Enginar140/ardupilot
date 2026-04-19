/*
  external control library for plane
 */


#include "AP_ExternalControl_Plane.h"
#if AP_EXTERNAL_CONTROL_ENABLED

#include "Plane.h"

/*
  Sets the target global position for a loiter point.
*/
bool AP_ExternalControl_Plane::set_global_position(const Location& loc)
{

    // set_target_location already checks if plane is ready for external control.
    // It doesn't check if flying or armed, just that it's in guided mode.
    return plane.set_target_location(loc);
}

/*
  Sets the target airspeed.
*/
bool AP_ExternalControl_Plane::set_airspeed(const float airspeed)
{
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    // The command is only valid in guided mode.
    if (plane.control_mode != &plane.mode_guided) {
        return false;
    }

    // Assume the user wanted maximum acceleration.
    const float acc_instant = 0.0;
    return plane.mode_guided.handle_change_airspeed(airspeed, acc_instant);
#else 
  return false;
#endif
}

/*
  Local-control fork: position target as a NED offset (metres) relative to
  the current location. Mirrors the MAVLink LOCAL_OFFSET_NED handler so DDS,
  Lua and MAVLink all share a single behavioural contract.
*/
bool AP_ExternalControl_Plane::set_position_NED_offset(const Vector3f &offset_ned_m, float yaw_rad)
{
    if (plane.control_mode != &plane.mode_guided) {
        return false;
    }

    Location target_loc = plane.current_loc;
    target_loc.offset(Vector3p{(ftype)offset_ned_m.x,
                               (ftype)offset_ned_m.y,
                               (ftype)offset_ned_m.z});

#if AP_FENCE_ENABLED
    if (!plane.fence.check_destination_within_fence(target_loc)) {
        return false;
    }
#endif

    if (!plane.set_target_location(target_loc)) {
        return false;
    }

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    if (!isnan(yaw_rad)) {
        plane.guided_state.target_heading = yaw_rad;
        plane.guided_state.target_heading_type = GUIDED_HEADING_HEADING;
        plane.guided_state.target_heading_accel_limit = radians(10.0f);
        plane.guided_state.target_heading_time_ms = AP_HAL::millis();
        plane.guided_state.target_heading_limit = false;
    }
#endif

    return true;
}

/*
  Local-control fork: position target as a body-frame offset (metres):
  x=forward, y=right, z=down. Rotates the horizontal component into NED
  using the current heading and delegates to set_position_NED_offset.
*/
bool AP_ExternalControl_Plane::set_position_BODY_offset(const Vector3f &offset_body_m, float yaw_rad)
{
    if (plane.control_mode != &plane.mode_guided) {
        return false;
    }

    const float yaw = plane.ahrs.get_yaw_rad();
    const float cy = cosf(yaw);
    const float sy = sinf(yaw);

    Vector3f offset_ned;
    offset_ned.x = cy * offset_body_m.x - sy * offset_body_m.y;
    offset_ned.y = sy * offset_body_m.x + cy * offset_body_m.y;
    offset_ned.z = offset_body_m.z;

    return set_position_NED_offset(offset_ned, yaw_rad);
}

#endif // AP_EXTERNAL_CONTROL_ENABLED
