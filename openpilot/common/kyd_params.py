"""Compatibility for renamed KYD settings and older KisaAgent clients."""
import os
from pathlib import Path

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

# These keys are rebuilt at startup and have no saved values to carry over.
_STARTUP_KEYS = {'FingerPrints', 'NetworkAddress', 'TrafficLight'}


def canonical_key(key: str) -> str:
  return LEGACY_KEY_NAMES.get(key, key)


def migrate_saved_keys(params) -> None:
  # Manager clears unknown keys at startup. Link the original bytes to the
  # new name first, without replacing a value already saved under that name.
  directory = Path(params.get_param_path())
  changed = False
  for old, new in LEGACY_KEY_NAMES.items():
    if old in _STARTUP_KEYS:
      continue
    try:
      os.link(directory / old, directory / new, follow_symlinks=False)
    except (FileNotFoundError, FileExistsError):
      continue
    changed = True
  if changed:
    fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
    try:
      os.fsync(fd)
    finally:
      os.close(fd)
