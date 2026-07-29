#ifndef WIFI_DEV_MODE_MIDDLEWARE_H
#define WIFI_DEV_MODE_MIDDLEWARE_H

// Wi-Fi "Remote Test Mode": a bench-test-only mode for this joystick-adjustment
// firmware. Entered by a long-press gesture (see RemoteStateMachine), it brings
// up a SoftAP + captive-portal web UI with two tools, reachable without any
// drone/body present:
//   /joystick - live joystick X/Y visualizer + raw parameter readout
//   /update   - Wi-Fi firmware update (OTA) for this remote
// This never returns to normal operation; it runs its own blocking loop until
// the button is held to cancel (-> deep sleep), matching the rest of the
// codebase's power-button conventions.
class WifiDevModeMiddleware {
public:
  static void startDevMode();
};

#endif // WIFI_DEV_MODE_MIDDLEWARE_H
