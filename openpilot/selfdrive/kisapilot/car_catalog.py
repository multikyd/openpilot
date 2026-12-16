"""Vehicle catalog for KisaAgent, derived from the registered platforms."""
from functools import cache


@cache
def car_catalog() -> tuple[str, list[dict]]:
  from opendbc.car.values import PLATFORMS

  # Use the manufacturer in the docs: a platform family can cover several makes.
  by_make: dict[str, set[tuple[str, str]]] = {}
  for platform_id, platform in PLATFORMS.items():
    if platform_id == "COMMA_BODY":
      continue
    for doc in platform.config.car_docs:
      by_make.setdefault(doc.make, set()).add((doc.name, platform_id))

  categories = [
    {"brand": make, "cars": [
      {"id": platform_id, "name": name}
      for name, platform_id in sorted(by_make[make], key=lambda row: (row[0].casefold(), row[1]))
    ]}
    for make in sorted(by_make, key=str.casefold)
  ]
  # Older KisaAgent versions expect newline-separated platform IDs.
  platform_ids = {platform_id for cars in by_make.values() for _, platform_id in cars}
  return "\n".join(sorted(platform_ids)), categories
