#!/usr/bin/env python3
from opendbc.dbc.generator.hyundai._radar_layout import side_radar_database


def generate():
  return {"hyundai_canfd_corner_radar_180.dbc": side_radar_database(identified=False)}
