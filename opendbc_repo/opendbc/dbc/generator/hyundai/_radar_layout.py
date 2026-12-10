"""Layout tables for the local Hyundai CAN FD radar DBCs."""

_DBC_HEADER = """VERSION ""


NS_ :
    NS_DESC_
    CM_
    BA_DEF_
    BA_
    VAL_
    CAT_DEF_
    CAT_
    FILTER
    BA_DEF_DEF_
    EV_DATA_
    ENVVAR_DATA_
    SGTYPE_
    SGTYPE_VAL_
    BA_DEF_SGTYPE_
    BA_SGTYPE_
    SIG_TYPE_REF_
    SIG_GROUP_
    SIG_VALTYPE_
    SIGTYPE_VALTYPE_
    BO_TX_BU_
    BA_DEF_REL_
    BA_REL_
    BA_DEF_DEF_REL_
    BU_SG_REL_
    BU_EV_REL_
    BU_BO_REL_
    SG_MUL_VAL_

BS_:

BU_: XXX RADAR
"""


def render_messages(addresses, stem, size, fields):
  signal_lines = [f" SG_ {name} : {encoding}" for name, encoding in fields]
  records = [
    "\n".join((f"BO_ {address} {stem}_{address:x}: {size} RADAR", *signal_lines))
    for address in addresses
  ]
  return "\n\n".join(records) + "\n"


def front_radar_database():
  layouts = (
    (range(0x210, 0x220), 32, _PAIRED_FRONT),
    (range(0x3A5, 0x3C5), 24, _CLASSIC_FRONT),
    (range(0x400, 0x41E), 24, _COMPACT_FRONT),
  )
  return _DBC_HEADER.replace("BU_: XXX RADAR", "BU_: XXX") + "\n" + "\n".join(
    render_messages(addresses, "RADAR_TRACK", size, fields) for addresses, size, fields in layouts
  )


def _side_slot(prefix, bit_positions):
  return tuple((prefix + field, f"{bit}|{encoding}")
               for (field, encoding), bit in zip(_SIDE_FIELDS, bit_positions, strict=True))


def side_radar_database(identified):
  first_slot = (24, 64, 78, 91, 104, 115)
  if identified:
    fields = _side_slot("DETECTION_", first_slot)
    fields = fields[:1] + _SIDE_IDENTITY + fields[1:]
    messages = render_messages(range(0x235, 0x249), "SIDE_DETECTION_TRACK", 32, fields)
  else:
    fields = _side_slot("TARGET_1_", first_slot) + _side_slot("TARGET_2_", (152, 192, 206, 219, 232, 243))
    messages = render_messages(range(0x180, 0x185), "SIDE_DETECTIONS_PAIR", 32, fields)
  return _DBC_HEADER + "\n" + messages


_SIDE_FIELDS = (
  ('CONFIDENCE', '7@1+ (1,0) [0|100] "%" XXX'),
  ('FORWARD_M', '13@1+ (0.05,0) [0|409.55] "m" XXX'),
  ('SIDEWAYS_M', '12@1+ (0.05,-102.4) [-102.4|102.35] "m" XXX'),
  ('FORWARD_MPS', '12@1+ (0.05,-100) [-100|104.75] "m/s" XXX'),
  ('SIDEWAYS_MPS', '10@1+ (0.05,-25) [-25|26.15] "m/s" XXX'),
  ('FORWARD_MPS2', '9@1- (0.05,0) [-12.8|12.75] "m/s^2" XXX'),
)


_SIDE_IDENTITY = (
  ('DETECTION_LIFETIME', '32|8@1+ (1,0) [0|255] "" XXX'),
  ('DETECTION_TRACK_TAG', '44|7@1+ (1,0) [0|127] "" XXX'),
)


_PAIRED_FRONT = (
  ('NEW_SIGNAL_25', '26|3@0+ (1,0) [0|7] "" XXX'),
  ('NEW_SIGNAL_24', '28|2@0+ (1,0) [0|3] "" XXX'),
  ('NEW_SIGNAL_21', '36|5@0+ (1,0) [0|31] "" XXX'),
  ('NEW_SIGNAL_20', '39|3@0+ (1,0) [0|7] "" XXX'),
  ('VALID_CNT1', '47|8@0+ (1,0) [0|255] "" XXX'),
  ('NEW_SIGNAL_15', '51|4@0+ (1,0) [0|15] "" XXX'),
  ('NEW_SIGNAL_14', '55|4@0+ (1,0) [0|15] "" XXX'),
  ('NEW_SIGNAL_5', '63|8@0- (1,0) [0|255] "" XXX'),
  ('LONG_DIST1', '64|12@1+ (0.05,0) [0|4095] "" XXX'),
  ('LAT_DIST1', '76|12@1- (0.05,0) [0|4095] "" XXX'),
  ('REL_SPEED1', '88|14@1- (0.01,0) [0|16383] "" XXX'),
  ('NEW_SIGNAL_16', '103|2@0+ (1,0) [0|3] "" XXX'),
  ('LAT_SPEED1', '104|13@1- (0.01,0) [0|8191] "" XXX'),
  ('REL_ACCEL1', '118|10@1- (0.05,0) [0|1023] "" XXX'),
  ('NEW_SIGNAL_27', '154|3@0+ (1,0) [0|7] "" XXX'),
  ('NEW_SIGNAL_26', '156|2@0+ (1,0) [0|3] "" XXX'),
  ('NEW_SIGNAL_23', '164|5@0+ (1,0) [0|31] "" XXX'),
  ('NEW_SIGNAL_22', '167|3@0+ (1,0) [0|7] "" XXX'),
  ('VALID_CNT2', '175|8@0+ (1,0) [0|255] "" XXX'),
  ('NEW_SIGNAL_13', '179|4@0+ (1,0) [0|15] "" XXX'),
  ('NEW_SIGNAL_12', '183|4@0+ (1,0) [0|15] "" XXX'),
  ('NEW_SIGNAL_11', '191|8@0- (1,0) [0|255] "" XXX'),
  ('LONG_DIST2', '192|12@1+ (0.05,0) [0|4095] "" XXX'),
  ('LAT_DIST2', '204|12@1- (0.05,0) [0|4095] "" XXX'),
  ('REL_SPEED2', '216|14@1- (0.01,0) [0|16383] "" XXX'),
  ('NEW_SIGNAL_17', '231|2@0+ (1,0) [0|3] "" XXX'),
  ('LAT_SPEED2', '232|13@1- (0.01,0) [0|8191] "" XXX'),
  ('REL_ACCEL2', '246|10@1- (0.05,0) [0|1023] "" XXX'),
)


_CLASSIC_FRONT = (
  ('VALID', '25|2@0+ (1,0) [0|3] "" XXX'),
  ('VALID2', '28|2@0+ (1,0) [0|3] "" XXX'),
  ('PROB', '30|10@1+ (1,0) [0|1023] "" XXX'),
  ('VALID_CNT', '47|8@0+ (1,0) [0|255] "" XXX'),
  ('NEW_SIGNAL_7', '51|4@0+ (1,0) [0|15] "" XXX'),
  ('NEW_SIGNAL_6', '55|4@0+ (1,0) [0|15] "" XXX'),
  ('NEW_SIGNAL_2', '62|7@0- (1,0) [0|127] "" XXX'),
  ('LONG_DIST', '63|13@1+ (0.05,0) [0|8191] "" XXX'),
  ('LAT_DIST', '76|12@1- (0.05,0) [0|4095] "" XXX'),
  ('REL_SPEED', '88|14@1- (0.01,0) [0|16383] "" XXX'),
  ('IN_MYLANE', '103|2@0+ (1,0) [0|3] "" XXX'),
  ('LAT_SPEED', '104|13@1- (0.01,0) [0|8191] "" XXX'),
  ('REL_ACCEL', '118|10@1- (0.05,0) [0|1023] "" XXX '),
)


_COMPACT_FRONT = (
  ('OBJECT_LENGTH', '41|7@1+ (0.1,0) [0|12.7] "m" XXX'),
  ('LONG_DIST', '64|11@1+ (0.1,0) [0|204.7] "m" XXX'),
  ('LAT_DIST', '75|12@1- (0.05,0) [-102.4|102.35] "m" XXX'),
  ('REL_SPEED', '87|11@1- (0.1,0) [-102.4|102.3] "m/s" XXX'),
)
