"""Compatibility for renamed KYD settings and older KisaAgent clients."""

LEGACY_KEY_NAMES = {
  "AdjustLaneOffset": "LaneCurveBiasM",
  "CameraYawTrimDeg": "CameraHeadingOffsetDeg",
  "CancelButtonMode": "CruiseCancelAction",
  "CanfdDebug": "HyundaiFdDiagnosticMode",
  "CarName": "ManualVehicleSelection",
  "CruiseButtonMode": "CruiseButtonActionMode",
  "CruiseButtonTest1": "StockCruisePressBurstLimit",
  "CruiseButtonTest2": "StockCruisePressCooldownFrames",
  "CruiseButtonTest3": "StockCruisePressRepeatCount",
  "DynamicTFollowLC": "LaneChangeFollowTimeScale",
  "EnableCornerRadar": "CornerRadarMode",
  "EnableRadarTracks": "FrontRadarTrackMode",
  "FingerPrints": "DetectedCanFingerprint",
  "HapticFeedbackWhenSpeedCamera": "SpeedCameraHapticMode",
  "IsLdwsCar": "UseClassicLaneWarning",
  "LatMpcAccelCost": "SteeringMpcAccelWeight",
  "LatMpcJerkCost": "SteeringMpcJerkWeight",
  "LatMpcMotionCost": "SteeringMpcMotionWeight",
  "LatMpcPathCost": "SteeringMpcPathWeight",
  "LatMpcSteeringRateCost": "SteeringMpcRateWeight",
  "LfaButtonMode": "LaneAssistButtonAction",
  "MaxAngleFrames": "HighSteerAngleFrameLimit",
  "MuteDoor": "SuppressDoorOpenAlert",
  "MuteSeatbelt": "SuppressSeatBeltAlert",
  "NetworkAddress": "NavigationDeviceAddress",
  "PaddleMode": "ShiftPaddleAction",
  "TrafficLight": "NavigationSignalSnapshot",
  "TurnSpeedControlMode": "CurveSpeedSourceMode",
}


def canonical_key(key: str) -> str:
  return LEGACY_KEY_NAMES.get(key, key)
