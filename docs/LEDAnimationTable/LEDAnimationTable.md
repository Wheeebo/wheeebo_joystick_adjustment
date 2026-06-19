| State | Event | LED Animation Function Name | Vibration Function Name |
|-------|-------|----------------------------|-------------------------|
| INITIALIZING | (Initial State) | InitializingInitialAnimation() | InitializingInitialVibration() |
|  | If Bond Exists | InitializingExistingBondAnimation() |  |
|  | START_SCANNING | InitializingStartScanningAnimation() |  |
|  | If Plugged In | InitializingChargingAnimation() |  |
| RECONNECTING | (Initial State) | ReconnectingInitialAnimation() |  |
|  | SERVER_NOT_FOUND | ReconnectingServerNotFoundAnimation() |  |
|  | NVS_NOT_FOUND | ReconnectingNVSNotFoundAnimation() |  |
|  | SERVER_FOUND | ReconnectingServerFoundAnimation() |  |
| SCANNING | (Initial State) | ScanningInitialAnimation() |  |
|  | SERVER_FOUND | ScanningServerFoundAnimation() |  |
|  | If Plugged In | ScanningChargingAnimation() |  |
|  | SERVER_NOT_FOUND | ScanningServerNotFoundAnimation() |  |
| CONNECTING | (Initial State) | ConnectingInitialAnimation() |  |
|  | DEVICE_CONNECTED | ConnectingDeviceConnectedAnimation() |  |
|  | SERVICE_REFUSED, PAIRING_CHARACTERISTIC_REFUSED, MSG_CHARACTERISTIC_REFUSED | ConnectingServiceRefusedAnimation() |  |
|  | If Plugged In | ConnectingChargingAnimation() |  |
| CONNECTED | (Initial State) | ConnectedInitialAnimation() |  |
|  | DEVICE_BONDED | ConnectedDeviceBondedAnimation() |  |
|  | If Plugged In | ConnectedChargingAnimation() |  |
|  | DEVICE_REJECTED | ConnectedDeviceRejectedAnimation() |  |
| BONDED | (Initial State) | BondedInitialAnimation() | BondedInitialVibration() |
|  | If Plugged In | BondedChargingAnimation() |  |
|  | DEVICE_DISCONNECTED, Server Action | BondedDeviceDisconnectedAnimation() |  |
| CHARGING | (Initial State) | ChargingInitialAnimation() |  |
|  | Charge full / Unplugged | ChargingCompleteAnimation() |  |
| SLEEP | (Initial State) | SleepInitialAnimation() |  |
|  | Wakeup | SleepWakeupAnimation() |  |