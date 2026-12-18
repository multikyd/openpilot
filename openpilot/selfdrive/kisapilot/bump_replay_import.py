"""One-time import of the reviewed a4/a5 bump observations on their source device."""
import base64
import hashlib
import json
from copy import deepcopy
from pathlib import Path

from openpilot.selfdrive.kisapilot.bump_learning import BumpMemory, MAX_RECORDS

MEMORY = "LearnedBumpLocations"
APPLIED = "BumpReplayA4A5Applied"


def load_observations(dongle_id, serial):
  # Keep route coordinates out of plaintext source and unrelated installations.
  # Device identifiers are a deployment scope, not a secret against log holders.
  from cryptography.fernet import Fernet, InvalidToken

  identity = f"KYDA-bump-a4-a5:{dongle_id}:{serial}".encode()
  key = base64.urlsafe_b64encode(hashlib.sha256(identity).digest())
  payload = Path(__file__).with_name("bump_a4_a5.fernet").read_bytes()
  try:
    return json.loads(Fernet(key).decrypt(payload))
  except InvalidToken:
    return None


def merge_observations(data, observations, base):
  # Use the live matcher's original/map-corrected anchor and direction.
  # Edit the original fields by index so unrelated records stay untouched.
  if not isinstance(data, dict) or data.get('version') != 1 or not isinstance(data.get('records'), list):
    raise ValueError("Unsupported bump memory")
  result = deepcopy(data)
  records = result['records']
  memory = BumpMemory(data)
  if len(memory.records) != len(records):
    raise ValueError("Invalid or oversized bump memory")
  memory.base = base
  indexed = {id(r): raw for r, raw in zip(memory.records, records, strict=True)}
  skipped = 0
  for item in sorted(observations, key=lambda r: r['replayed_kph']):
    point = item['lat'], item['lon'], item['heading']
    match = memory._find(*point)
    front = item['front']
    if match is None:
      if len(records) >= MAX_RECORDS:
        skipped += 1
        continue
      match = memory._record(*point, known=True)
      raw = indexed[id(match)] = match
      records.append(raw)
      # One recorded crossing cannot trigger a standalone local speed cap.
      raw.update(passes=1, last_peak=item['peak'], last_speed=front['speed'], last_front=front,
                 physical_passes=int(front['sharp'] and item['peak'] >= 3.))
    else:
      raw = indexed[id(match)]
    # Never replay finish_pass: the device may have counted this very crossing.
    # A neutral replay's initial 30 km/h is not evidence against a learned speed.
    if front['sharp']:
      raw['target'] = min(float(raw['target']), match['manual_cap'], item['replayed_kph'])
      raw.update(impact_learned=True, smooth=0)
      raw.pop('override_passes', None)
    raw['replay_a4_a5'] = front
  return result, skipped


def import_once(params, dongle_id, serial):
  if params.get_bool(APPLIED):
    return
  observations = load_observations(dongle_id, serial)
  if observations is None:
    return
  # A failed JSON conversion in Params.get also returns None. Only a genuinely
  # absent parameter may start with an empty list.
  try:
    data = json.loads(Path(params.get_param_path(MEMORY)).read_bytes())
  except FileNotFoundError:
    data = dict(version=1, records=[])
  merged, skipped = merge_observations(data, observations, params.get("BumpTargetKph", return_default=True))
  if merged != data:
    params.put(MEMORY, merged, block=True)
  if params.get(MEMORY) != merged:
    raise OSError("Bump memory write verification failed")
  params.put_bool(APPLIED, True, block=True)
  return skipped
