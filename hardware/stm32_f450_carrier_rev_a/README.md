# STM32 F450 module-carrier PCB — Rev A

This folder is the KiCad 10 prototype package for the module carrier
used by the STM32 flight-controller firmware.

## Open and inspect

- `stm32_f450_carrier_rev_a.kicad_pro` — KiCad project.
- `stm32_f450_carrier_rev_a.kicad_pcb` — routed two-layer PCB.
- `board-preview.png` and `board-top.png` — rendered board views.
- `assembled-preview.png` — populated view with a published Blue Pill model
  and illustrative sensor module models.
- `3dmodels/carrier_assembly.wrl` — portable assembly model attached to J1;
  keep this folder beside the board file when opening KiCad's 3D Viewer.
- `board-layout.svg` — printable 1:1 fit-check drawing.
- `pinmap.csv` — connector-to-MCU mapping.
- `BOM.csv` — assembly bill of materials.
- `drc.rpt` — KiCad DRC result (zero violations; zero unconnected pads).
- `functional-schematic.svg` — firmware-level wiring diagram (a copy of `docs/schematic.svg`; regenerate with `python3 docs/make_schematic.py`).
- There is no native `.kicad_sch` schematic or ERC report yet: Rev A was laid out
  directly in the PCB editor from the firmware pin map. The netlist lives in the
  board file and in `pinmap.csv`; a proper KiCad schematic is on the roadmap.
- `fabrication/` — Gerbers, plated/non-plated drill files, and drill maps.

## Fabrication assumptions

- 2 layers, FR-4, 1.6 mm thickness, 1 oz copper.
- Default finish and solder-mask color are acceptable.
- Board outline is 90 × 70 mm.

## Power input (J11, F1, D3)

The 5 V rail (Blue Pill 5V pin, receiver, GPS, telemetry radio) can be fed
from one of two places:

| Source | Path | Notes |
|---|---|---|
| ESC1 BEC | J6 pin 2 → 5 V rail directly | Default, as on the flown build. J7–J9 BEC pins are not connected, so BECs are never paralleled. |
| External 5 V (UBEC or power module) | J11 pin 1 → F1 → D3 → 5 V rail | Optional, for a cleaner or stronger supply. |

- **J11** is the optional external 5 V input (pin 1 = +5 V, pin 2 = GND).
- **F1** is a 500 mA resettable PTC fuse. It limits the current a shorted
  module or wiring fault can draw from that input.
- **D3** is an SS14 Schottky diode in series. It blocks a reversed J11 plug,
  and stops the ESC1 BEC or USB from back-feeding into the external supply.
  It drops about 0.3–0.5 V, so feed J11 with 5.0–5.5 V.

Use one source at a time. If you use J11, remove or cut the red BEC wire on
ESC1, because the J6 path has no diode. The rail carries only logic loads
(about 250 mA: MCU, sensors, receiver, GPS, radio, LEDs). Power servos or a
payload-release mechanism from their own BEC, not from this rail.

Silkscreen marks the function of every connector pin. D1–D3 have a cathode
bar on pad 2.

## Prototype warning

The preview images use the complete published YAAJ Blue Pill CAD assembly,
including sockets, USB, jumpers, components and SWD header. That third-party
model is not bundled in Git because its redistribution license is unconfirmed.
See `MODEL_SOURCES.md` for the optional download and placement instructions.
Without it, KiCad will omit the Blue Pill body from the 3D view; copper and
fabrication outputs are unaffected. The sensor models remain approximate illustrations.
The renders predate the 7-pin U4 (GY-63) footprint and still show a 6-pin
barometer model and no pin labels; copper, silkscreen, Gerbers and
`board-layout.svg` are current.
The revised placement removes the modeled overlap and sensor overhang.
Verify real module envelopes and orientation before manufacture; copper DRC
does not establish module compatibility. Previous exports used incorrect
Blue Pill socket spacing and pin ordering and are superseded by this update.
GPS, receiver, telemetry radio and ESC units are external; their carrier
connectors are shown, not those external units. Model labels may not appear
in KiCad because its VRML importer does not render Text nodes.

This is flight-critical prototype hardware, not a certified flight controller.
The DRC report lists ignored checks, including missing footprint courtyards;
zero reported violations is not a complete mechanical-clearance review.
Review backfeeding and power-source selection (see "Power input" above)
before connecting USB, an external supply or any ESC BEC together.
Verify actual clone-module pin order and socket spacing before manufacture.
Continuity-test every power rail, bring it up with current limiting, validate
all sensor axes and motor mapping, and perform bench tests with propellers
removed before any restrained or free-flight test.
