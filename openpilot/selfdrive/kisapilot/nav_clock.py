from datetime import UTC, datetime, timedelta
from pathlib import Path
import subprocess

from openpilot.common.swaglog import cloudlog


ZONE_ROOT = Path("/usr/share/zoneinfo")
LOCAL_TIME_ZONE = Path("/data/etc/localtime")


def sync_navigation_clock(epoch_seconds: int, zone_name: str) -> None:
  requested = datetime.fromtimestamp(epoch_seconds, UTC)
  try:
    has_zone = LOCAL_TIME_ZONE.stat().st_size > 0
  except OSError:
    has_zone = False
  if has_zone and abs(datetime.now(UTC) - requested) < timedelta(seconds=10):
    return

  # KYD: Accept only a zoneinfo file and pass values directly to the commands.
  if not isinstance(zone_name, str):
    return
  zone_path = ZONE_ROOT / zone_name
  try:
    zone_root = ZONE_ROOT.resolve()
    if Path(zone_name).is_absolute() or not zone_path.resolve(strict=True).is_relative_to(zone_root) or not zone_path.is_file():
      cloudlog.warning("Navigation time zone is invalid")
      return
    subprocess.run(("sudo", "ln", "-sfnT", str(zone_path), str(LOCAL_TIME_ZONE)), check=True)
    utc_value = requested.replace(tzinfo=None).isoformat(sep=" ")
    subprocess.run(("date", "-u", "--set", utc_value), check=True)
  except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError):
    cloudlog.exception("Navigation clock update failed")
