#!/usr/bin/env python3
from opendbc.dbc.generator.hyundai._radar_layout import front_radar_database


def generate():
  return {"hyundai_canfd_radar.dbc": front_radar_database()}
