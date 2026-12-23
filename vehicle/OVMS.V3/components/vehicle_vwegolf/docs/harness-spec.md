<!-- SPDX-FileCopyrightText: 2026 Andreas Jansson -->
<!-- SPDX-License-Identifier: MIT -->

# J533 to OVMS harness adapter: specification

| Field | Value |
|-------|-------|
| Title | J533 to OVMS harness adapter |
| Supplementary title | VW e-Golf, 2014-2020 |
| Document type | Product specification |
| Identification number | OVMS-VWEG-J533-001 |
| Revision | 0.1 |
| Date of issue | 2026-12-23 |
| Document status | Draft |
| Legal owner | Andreas Jansson (GitHub: slothish) |
| Created by | Andreas Jansson |
| Adapter design and pinout | Mikus Ančevs (GitHub: mikus-ancevs), first published in `index.rst`, 2026-02-08 |
| Signal names of all pins, wire size | Nick (GitHub: nickb24), schematic of 2026-10-15 |
| Approved by | TBD |
| Language | en |
| License | MIT, see the `LICENSE` file of this repository |
| Copyright | © 2026 Andreas Jansson |

The header uses the data fields of ISO 7200.

**Status: DRAFT, not ready for manufacture.** Values marked *placeholder* or *TBD* are not confirmed.
See [Open items](#open-items).

The adapter goes between the J533 gateway and the car harness, and gives the OVMS module power and three CAN buses.
It is a cable: no circuit board, and no cut or spliced wires in the car.

- Schematic: [j533_to_ovms.svg](j533_to_ovms.svg)
- WireViz source, for the drawing and the bill of materials: [j533_harness.yml](j533_harness.yml)
- Installation and use of the buses: [index.rst](index.rst)

## Connectors

| ID | Connector | Contacts | Mates with | Name in the schematic |
|----|-----------|----------|------------|-----------------------|
| X1 | 20-pin, black, from kit VW 8E0972420 | male | red connector of the car harness | J533 |
| X2 | 20-pin, red, from kit VW 8E0972420 | female | J533 gateway | J533_EXT |
| X3 | DB9 (DE-9) | female | OVMS module, port "VEHICLE" | OVMS_DB9 |

Pin numbers are the numbers moulded on the housings. A drawing that shows pin 1 on X1 and X2, from the mating face and
from the wire side, is necessary before manufacture (TBD).

## Wire list

Extension (X1 to X2): 20 wires, straight through. Branch (X1 to X3): 8 wires.

| X1 | X2 | X3 | Signal | Twisted with (X1 pin) |
|----|----|----|--------|-----------------------|
| 1  | 1  | 9  | +12V | - |
| 2  | 2  | -  | reserved | - |
| 3  | 3  | -  | LIN (battery monitor) | - |
| 4  | 4  | -  | reserved | - |
| 5  | 5  | 6  | Comfort CAN- | 15 |
| 6  | 6  | 4  | Powertrain CAN- | 16 |
| 7  | 7  | -  | Extended CAN- | 17 |
| 8  | 8  | -  | Suspension CAN- | 18 |
| 9  | 9  | 2  | OBD CAN- | 19 |
| 10 | 10 | -  | Infotainment CAN- | 20 |
| 11 | 11 | 3  | Ground | - |
| 12 | 12 | -  | Ground | - |
| 13 | 13 | -  | LIN | - |
| 14 | 14 | -  | LIN | - |
| 15 | 15 | 8  | Comfort CAN+ | 5 |
| 16 | 16 | 5  | Powertrain CAN+ | 6 |
| 17 | 17 | -  | Extended CAN+ | 7 |
| 18 | 18 | -  | Suspension CAN+ | 8 |
| 19 | 19 | 7  | OBD CAN+ | 9 |
| 20 | 20 | -  | Infotainment CAN+ | 10 |

X3 pin 1 is not connected. Pins 2 and 4 have no known function in the e-Golf. They are connected so that the adapter
passes on every contact of the car harness.

## Wire and assembly

| Item | Value | Status |
|------|-------|--------|
| Length X1 to X2 | 200 mm | placeholder |
| Length X1 to X3 | 200 mm | placeholder |
| Length tolerance | TBD | |
| Wire size | 0.35 mm² (about 22 AWG), stranded, all wires | same as the factory wiring, per the schematic |
| Wire type (insulation, temperature class) | TBD | |
| Wire colours | as in the WireViz source | placeholder |
| Twist pitch of the CAN pairs | TBD | |
| Outer protection (tape or sleeve) | TBD | |

- X1 pins 1, 5, 6, 9, 11, 15, 16 and 19 hold two wires in one terminal. The terminal must be rated for 2 x 0.35 mm².
- Do not solder or splice the wires between X1 and X2. They carry the car's own buses.
- Keep the CAN pairs twisted as near to the terminals as possible, in the extension and in the branch.
- X3 must have a backshell with strain relief and screws.
- The cable must have strain relief at X1 and X2. No terminal may carry the weight of the OVMS module.

## Bill of materials

Quantities for one adapter.

| Qty | Part | Part number |
|-----|------|-------------|
| 1 | Housing 20-pin, black, male contacts (X1) | VW 8E0972420 (kit), manufacturer number TBD |
| 1 | Housing 20-pin, red, female contacts (X2) | VW 8E0972420 (kit), manufacturer number TBD |
| 20 | Terminal for X1, male | TBD |
| 20 | Terminal for X2, female | TBD |
| 1 | DB9 female (X3) | Nedis DB9 female (Kjell p18056), or equivalent |
| 1 | DB9 backshell with strain relief and screws | TBD |
| 5.6 m | Wire 0.35 mm² (28 x 200 mm, without allowance for twist and cut-off) | TBD |

## Test

Test each adapter before delivery:

1. Continuity: each connection in the wire list, end to end. Maximum resistance TBD.
2. Isolation: no connection between any two different rows of the wire list. This includes pin 11 to pin 12, which are
   separate wires in the adapter.
3. Pin 1 of X3: no connection.
4. Pull test of the terminals. Force TBD, from the terminal data sheet.

Test each design sample in a car as well: all control units answer, a diagnostic scan shows no new fault codes, and
OVMS receives data on can1, can2 and can3.

## Open items

1. Manufacturer part numbers for the housings and terminals.
2. Pin 1 drawing for X1 and X2.
3. Lengths. Measure in a car: the space behind the gateway, and the distance to the location of the OVMS module.
4. Pins 2 and 4: the schematic shows them as not used and not connected. Update the schematic to agree with this
   specification.
5. +12V: find the rating of the car fuse for pin 1, and decide if the branch to X3 needs its own fuse.
6. All values marked TBD above.
