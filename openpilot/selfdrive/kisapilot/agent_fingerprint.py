"""Read the current firmware fingerprint without querying the vehicle."""
from pathlib import Path
import subprocess
import sys


def format_car_params(cp):
  firmware = list(cp.carFw)
  if not firmware:
    return None
  lines = [f"Platform: {cp.carFingerprint}", "", "FW fingerprint:", ""]
  for fw in firmware:
    subaddress = None if fw.subAddress == 0 else fw.subAddress
    lines.extend([f"    (Ecu.{fw.ecu}, {hex(fw.address)}, {subaddress}): [",
                  f"      {bytes(fw.fwVersion)!r},", "    ],"])
  lines.extend(["", f"VIN: {cp.carVin}"])
  return "\n".join(lines)


def get_fingerprint(params, repo, log_root):
  from opendbc.car import structs
  if params is not None:
    raw = params.get("CarParams")
    if raw:
      with structs.CarParams.from_bytes(raw) as cp:
        result = format_car_params(cp)
      if result:
        return result, "CarParams"

  root = Path(log_root)
  candidates = [p for p in root.glob("*--*/qlog.zst") if p.is_file() and p.stat().st_size]
  if not candidates:
    raise ValueError("차량 파라미터와 완료된 qlog가 없습니다. 차량 연결 후 다시 확인해 주세요.")
  latest = max(candidates, key=lambda p: p.parent.stat().st_mtime_ns)
  route = latest.parent.name.rsplit("--", 1)[0]
  first = root / (route+"--0") / "qlog.zst"
  source = first if first.is_file() and first.stat().st_size else latest
  script = Path(repo) / "tools/scripts/fingerprint_from_route.py"
  if not script.is_file():
    raise ValueError(f"핑거프린트 스크립트가 없습니다. {script}")
  result = subprocess.run([sys.executable, str(script), str(source)], cwd=repo,
                          capture_output=True, text=True, timeout=12)
  if result.returncode:
    raise ValueError((result.stderr or result.stdout).strip()[-3000:])
  output = result.stdout.strip()
  if "FW fingerprint:" not in output:
    raise ValueError("로그에 펌웨어 핑거프린트가 없습니다. 차량이 인식된 주행 로그가 필요합니다.")
  return output, str(source)
