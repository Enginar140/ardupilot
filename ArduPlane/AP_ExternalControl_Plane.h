
/*
  external control library for plane
 */
#pragma once

#include <AP_ExternalControl/AP_ExternalControl.h>

#if AP_EXTERNAL_CONTROL_ENABLED

#include <AP_Common/Location.h>

class AP_ExternalControl_Plane : public AP_ExternalControl {
public:
    /*
        Sets the target global position for a loiter point.
    */
    bool set_global_position(const Location& loc) override WARN_IF_UNUSED;

    /*
        Sets the target airspeed.
    */
    bool set_airspeed(const float airspeed) override WARN_IF_UNUSED;

    /*
        Local-control fork: position offset in earth-frame NED (metres).
        Generates a synthetic Location from current_loc + offset and forwards
        it to GUIDED. Optional yaw_rad triggers GUIDED_CHANGE_HEADING slew.
    */
    bool set_position_NED_offset(const Vector3f &offset_ned_m, float yaw_rad) override WARN_IF_UNUSED;

    /*
        Local-control fork: position offset in body frame (forward, right, down).
        Rotates the horizontal component into NED via current AHRS yaw, then
        forwards to set_position_NED_offset.
    */
    bool set_position_BODY_offset(const Vector3f &offset_body_m, float yaw_rad) override WARN_IF_UNUSED;

};

#endif // AP_EXTERNAL_CONTROL_ENABLED
