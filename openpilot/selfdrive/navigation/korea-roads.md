# Korea road background

The bundled `korea-roads.pmtiles` is an offline, road-only selection from
[Protomaps 2026-12-16](https://build.protomaps.com/20261216.pmtiles), v4.15.2.
Data (c) [OpenStreetMap contributors](https://www.openstreetmap.org/copyright).
The derived database is available under the [Open Database License 1.0](https://opendatacommons.org/licenses/odbl/1-0/).

The zoom-15 extract covers the South Korean mainland and major islands, including Jeju.
It is a fixed snapshot. Individual roads and small islands may be missing.
It retains line geometry and the kind, kind_detail, is_bridge and is_tunnel
attributes used by the stock renderer. It does not supply routing or model inputs.
To replace the snapshot, use a gzip-compressed MVT PMTiles v3 archive with the
Protomaps roads schema, check the coverage tests, and update this source notice.

SHA-256: db853b8a879a51c7aa1d3c8d1782b72e59dbae2b767ca10a6478e1ed8c03dcba
