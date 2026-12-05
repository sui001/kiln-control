# Wiring: Waveshare ESP32-S3-Matrix build (v2.1, `kiln_matrix_controller/`)

Proven on the bench on 26 Sep 2026: all three relays click on GPIO39. Pins match the sketch header
and `#define`s in `kiln_matrix_controller.ino`.

![Coil wiring](coil_wiring.svg)

## Pins

| Part | Pin | Matrix |
|---|---|---|
| MAX31855 (FSPI) | SCK / CS / SO | GP36 / GP37 / GP38 |
| | 10 nF across T+ / T- | |
| ILI9341 TFT (HSPI) | CS / RST / DC / MOSI / SCK | GP1 / GP2 / GP3 / GP4 / GP5 |
| ULN2003 | IN1 + IN2 + IN3 (tied) | GP39 |
| ULN2003 | "-" header | 12 V PSU - **and** ESP GND |
| ULN2003 | "+" header | 12 V PSU + via 1-2 A fuse |
| ULN2003 | JST pin 5 (+V) | coil + loop, via the lid safety switch |
| ULN2003 | JST pins 1-3 (OUT1-3) | coil - loop |

## How coil + and - were decided

- The relays are Deltrol 275F102C12D, **12 VDC coils**, one per phase.
- Thin pink wires are the coils; thick braided wires are the 240 V element contacts (leave alone).
- The pink wires loop relay to relay as **two loops**: the three coils are in parallel.
- We found no + / - marking on the relays. One loop was **chosen** as "+" (to 12 V), the other as "-"
  (to ULN OUT1-3), because the ULN2003 switches the negative side.
- JST pin 5 was found to be +V by continuity to the ULN "+" header pin.
- The first tries failed (12 V at the join, 0 V across a coil) because the lid safety switch is in series
  with the coil loop. With it defeated, all three clicked.

![Coil terminals, a/b guess](photos/coil_terminals_guess.jpg)

**a / b above is a GUESS**, made from the photo: it assumes each relay's left coil terminal is on one loop
and its right one on the other. Relay 1's second terminal is hidden behind the braid. The photo was taken
before the rewire, so it cannot show which loop went to +. To confirm, with power off, use continuity from
the wire on JST pin 5 (+) and from the wire on ULN OUT1-3 (-) to each terminal, then update this page.

**Before rewiring:** tag the loop that is on 12 V and put it back the same way round (we never confirmed
whether the coils care about polarity).
**Before any firing:** the lid switch must be back in the coil + loop.

## Photos (26 Sep 2026)

Marked up with `annotate_photos.py`; originals in `photos/original/`.

![Relays](photos/relays_annotated.jpg)
![Control box](photos/coilbox_annotated.jpg)
![ULN2003](photos/uln2003_annotated.jpg)

The ULN2003 photo labels the 5-pin JST as a whole: which end is pin 5 was found with a meter, not from
the silkscreen.
