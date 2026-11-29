# Phase 1 — Evidence Organization and Provenance

## Status

Phase 1 code and unit/integration verification: **IMPLEMENTED**

Live Webots verification: **NOT TESTED**

## Implemented

- Added `results_unit/`, `results_integration/`, `results_live/` and
  `results_quarantine/` organization.
- Extended evidence indexing to recognize the new roots.
- Added strict evidence record validation.
- Added `validate_evidence` MCP tool.
- Added tests preventing fake or mock records from being labeled LIVE VERIFIED.
- Preserved historical evidence unchanged.

## Evidence status rules

| Status | Meaning |
|---|---|
| `LIVE VERIFIED` | Genuine Webots execution with real pose and evidence |
| `FAILED` | Genuine execution or test failed |
| `NOT TESTED` | No valid live execution occurred |

Unit tests never establish LIVE VERIFIED status.

## Historical evidence

Historical reports remain in their original directories.
They are not reclassified or deleted by the Phase 1 implementation.
The evidence index distinguishes source location and result markers but
does not manufacture provenance for reports that lack it.
