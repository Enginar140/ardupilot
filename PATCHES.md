# Local Control Fork — Patch Tracking

This branch (`feature/local-control`) extends ArduPlane's GUIDED mode to accept body-frame and local-frame position offset commands from a companion computer. It is maintained as a hard fork of upstream ArduPilot.

## Branch Info

- **Branch**: `feature/local-control`
- **Forked from upstream commit**: `66d60b75832c8f46f9d1ada9a209a504f836aa6c` (master, "SITL: Put SIM::Battery's temperature update into a function")
- **Upstream**: https://github.com/ArduPilot/ardupilot.git

## Goal

Allow a companion computer to send `SET_POSITION_TARGET_LOCAL_NED` MAVLink messages with **body-relative** or **local-relative** position offsets while in GUIDED mode. The firmware converts the offset to a synthetic global waypoint and flies it using existing L1 + TECS controllers. All safety layers (geofence, bank limit, stall prevention, TECS climb/sink limits) remain active.

Use cases:

- Body-frame waypoint tweaks: "fly 100 m forward and 20 m to the right"
- Bearing-based planning: "fly 250 m on bearing 045 with +50 m altitude"
- Vision-based pursuit: "target appears at +15 deg yaw, -5 deg pitch, ~80 m range"

The companion side exposes three wrappers (cartesian, polar, vision-LOS) that all marshal to the same MAVLink message; the firmware needs only one extended handler.

## Files Modified vs. Upstream

| File | Change | Upstream rebase risk |
|------|--------|----------------------|
| `ArduPlane/GCS_MAVLink_Plane.cpp` | Rewrote `handle_set_position_target_local_ned` to accept BODY_OFFSET_NED / LOCAL_OFFSET_NED with full position + optional yaw + fence check | **High** — file changes frequently upstream |
| `ArduPlane/AP_ExternalControl_Plane.{h,cpp}` | Added `set_position_NED_offset` and `set_position_BODY_offset` overrides | Low — file is small and stable |
| `libraries/AP_ExternalControl/AP_ExternalControl.h` | Added two virtual methods to base class with default `return false` | Low — base class is rarely touched |
| `ArduPlane/fence.cpp` | In `Plane::fence_check`, suppress recurring `"<fence_type> breached"` STATUSTEXT when `FENCE_ACTION == REPORT_ONLY`. Backup-fence retrigger every ~100 m of outward drift was flooding companion logs while the operator had explicitly chosen the silent reporting mode. Breach state remains visible via `MSG_FENCE_STATUS` and dataflash `ERR` events. Other fence actions (RTL, LAND, GUIDED, etc.) keep the original STATUSTEXT so emergency situations are still announced. | Low — single guarded conditional, no semantics change for non-REPORT_ONLY actions |
| `ArduPlane/GCS_MAVLink_Plane.cpp` (yaw-slew accel limit) | When the new `handle_set_position_target_local_ned` honours an optional `yaw` target it writes `guided_state.target_heading_accel_limit`. The first cut hard-coded `radians(10.0f)` (~0.175 m/s², which is **lateral acceleration in m/s²**, not rad/s as the variable name might suggest). The slew controller then derived `bank_limit = atan(0.175/9.81) ≈ 1°`, so the plane was effectively **prevented** from yawing toward the requested heading. Replaced with `GRAVITY_MSS * tan(ROLL_LIMIT)` so the accel limit matches the airframe's configured roll envelope and the plane can actually turn. Also added the `guidedHeading.reset_I()` call that vanilla `MAV_CMD_GUIDED_CHANGE_HEADING` performs, so a stale integrator from a previous heading target does not bias the new slew. | Low — same code path as upstream slew commands |
| `ArduPlane/GCS_MAVLink_Plane.cpp` (yaw-slew clear on absent yaw) | When a `SET_POSITION_TARGET_LOCAL_NED` arrives with the YAW IGNORE bit set, explicitly clear `guided_state.target_heading_type = GUIDED_HEADING_NONE`. Without this, a stale yaw target from a prior message would keep overriding `nav_roll_cd` in `ModeGuided::update()` and prevent the plane from following the new waypoint cleanly. Mirrors what `MAV_CMD_DO_REPOSITION` already does. | Low — only resets a slew flag we manage ourselves |

(This list will grow as patches land. Update with each commit.)

## Behavioural Contract

1. Active **only** when `control_mode == &mode_guided`.
2. `MAV_FRAME_BODY_OFFSET_NED` and `MAV_FRAME_BODY_NED`: `(x, y, z)` interpreted as forward / right / down in metres relative to current heading. Internally rotated to NED via current AHRS yaw.
3. `MAV_FRAME_LOCAL_OFFSET_NED` and `MAV_FRAME_LOCAL_NED`: `(x, y, z)` interpreted as north / east / down in metres relative to current location.
4. Other frames: rejected with `MAV_SEVERITY_WARNING` text.
5. `type_mask` velocity / accel / yaw_rate bits are **ignored** in this phase. Only position bits and the YAW bit are consulted.
6. If all three position-ignore bits are set, the message is silently discarded (no-op).
7. The synthetic waypoint is checked against `AC_Fence::check_destination_within_fence` before being committed; out-of-fence targets are rejected with a warning text.
8. Optional `yaw` (when not ignored) is fed into the existing `MAV_CMD_GUIDED_CHANGE_HEADING` slew machinery (`guided_state.target_heading`, type `GUIDED_HEADING_HEADING`).
9. The waypoint is delivered to flight via `Plane::set_guided_WP`, so all existing GUIDED behaviour (alt-slope, terrain, loiter on arrival, crosstrack reset) applies unchanged.
10. No changes to L1, TECS, fence breach response, RC failsafe, or load-factor enforcement.

## Phased Plan & Status

- **Phase 0**  Branch + PATCHES.md skeleton + Cygwin SITL build verified  **DONE**
- **Phase 1a** Handler rewrite (BODY_OFFSET_NED + LOCAL_OFFSET_NED + position + optional yaw + fence)  **DONE**
- **Phase 1b** `AP_ExternalControl_Plane` API extension (DDS / Lua bonus)  **DONE**
- **Phase 1c** Companion-side `FlightCommander` 4 wrappers + `NavigationEngine` 4 wrappers  **DONE**
- **Phase 1d** `qr_dive_mode` ported off `flyLocalVelocity` to `flyBearing`  **DONE**
- **Phase 1e** SITL build (custom arduplane.exe) + cpp_uav build  **DONE**; runtime test matrix **PENDING**
- **Phase 1f** Companion perception integration (`PerceptionEngine`, frame-aware `dispatchPerceptionTarget`, `releaseGuidedHold`, QR_DIVE perception terminal, FOLLOW vision fallback, configurable `qr_dive.on_complete`)  **DONE** -- pure companion-side change, no firmware modifications. ArduPlane sees only the existing `SET_POSITION_TARGET_LOCAL_NED` traffic (BODY_OFFSET_NED / LOCAL_OFFSET_NED), so the local-control fork is fully reused.
- **Phase 2** (future, gated on need): velocity / yaw_rate support with timeout state machine.

## Companion-Side API (cpp_uav)

- `comm::FlightCommander`
  - `flyToBodyOffset(forward, right, down, yaw=NaN)`     -> BODY_OFFSET_NED
  - `flyToLocalOffset(north, east, down, yaw=NaN)`        -> LOCAL_OFFSET_NED
  - `flyToBearingOffset(bearing_deg, dist, alt_off, yaw)` -> LOCAL_OFFSET_NED
  - `flyToVisionTarget(yaw_off, pitch_off, range, yaw)`   -> BODY_OFFSET_NED
  - All four marshal through a single `sendLocalNedTarget()` helper that
    masks off velocity/accel/yaw_rate bits.
- `nav::NavigationEngine`
  - `flyBodyOffset / flyLocalOffset / flyBearing / pursueVisionTarget`
    add command-rate throttling on top of the FlightCommander API.
  - `dispatchPerceptionTarget(const PerceptionTarget&)` routes a perception
    output to the matching wrapper based on its `frame` field (BODY ->
    flyBodyOffset, LOCAL_NED -> flyLocalOffset, POLAR -> flyBearing,
    VISION_LOS -> pursueVisionTarget). Mission modes use this so vision/QR
    pipelines stay decoupled from the underlying MAVLink frame choice.
  - `releaseGuidedHold()` sends one zero-magnitude BODY_OFFSET_NED with
    YAW_IGNORE so the firmware clears any sticky `guided_state.target_heading`
    from the previous mode. Called automatically on every autonomous-mode
    transition and after QR_DIVE completion.
- `perception::PerceptionEngine`
  - Owns a registry of `IPerceptionModule` plugins; one is active at a time.
  - Periodically polls the active module and publishes a `PerceptionEvent`
    on the EventBus. Mission modes subscribe and call
    `dispatchPerceptionTarget` with the latest lock.
  - Reference modules: `SimpleVisionTracker` (camera-frame LOS, falls back to
    WorldModel opponent if no injection) and `SimpleQRDetector` (camera-frame
    LOS or world-pose LOCAL_NED). Both are stand-ins so a real CV pipeline
    (YOLO/AprilTag/zxing) can drop in without touching mission logic.
- `mission.qr_dive.on_complete` yaml key (`rtl` | `patrol` | `loiter`,
  default `rtl`) drives `MissionDirector::onQRDiveComplete()`. RTL hands
  control back to ArduPilot RTL; PATROL re-engages the patrol pattern;
  LOITER demotes to ARDUPILOT and commands `MAV_CMD_NAV_LOITER_UNLIM`
  via mode change.

## Rebasing Onto Upstream

Periodically (every 1-2 months) rebase onto upstream master:

```bash
git fetch origin
git rebase origin/master
# Resolve conflicts (most likely in ArduPlane/GCS_MAVLink_Plane.cpp)
# Verify with SITL test matrix afterwards.
```

Conflict hotspots:

- `ArduPlane/GCS_MAVLink_Plane.cpp` `handle_set_position_target_local_ned` (whole function rewritten in our fork)
- `ArduPlane/GCS_MAVLink_Plane.cpp` `handle_message` switch (no change in our fork yet, but if upstream adds new cases nearby, context may shift)

If upstream adds richer LOCAL_NED handling itself, prefer their implementation and re-apply our type_mask / fence semantics on top.

## Testing

See `cpp_uav/SITL_LOCAL_CONTROL_TEST_PLAN.md` (added in Phase 1e) for the nine-scenario SITL matrix.
