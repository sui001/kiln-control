"""Mark up the 26 Sep 2026 kiln photos.
Usage (from docs/): python annotate_photos.py photos/original photos "<short commit> (<date>)" """
import sys
from PIL import Image, ImageDraw, ImageFont

src, out, version = sys.argv[1], sys.argv[2], sys.argv[3]
F = lambda s: ImageFont.truetype("C:/Windows/Fonts/arialbd.ttf", s)
PINK, YEL, CYAN, RED, WHITE = (255, 80, 200), (255, 220, 0), (0, 220, 255), (255, 50, 50), (255, 255, 255)


def label(d, xy, text, col, size=46, arrow_to=None):
    f = F(size)
    x, y = xy
    l, t, r, b = d.multiline_textbbox((x, y), text, font=f, spacing=6)
    if arrow_to:
        for tx, ty in arrow_to:
            cx, cy = (l + r) / 2, (t + b) / 2
            d.line([(cx, cy), (tx, ty)], fill=(0, 0, 0), width=14)
            d.line([(cx, cy), (tx, ty)], fill=col, width=7)
            d.ellipse([tx - 16, ty - 16, tx + 16, ty + 16], outline=(0, 0, 0), width=11)
            d.ellipse([tx - 16, ty - 16, tx + 16, ty + 16], outline=col, width=6)
    d.rectangle([l - 14, t - 10, r + 14, b + 12], fill=(0, 0, 0, 215), outline=col, width=5)
    d.multiline_text((x, y), text, font=f, fill=col, spacing=6)


def footer(d, w, h, text):
    f = F(30)
    l, t, r, b = d.textbbox((0, 0), text, font=f)
    d.rectangle([w - (r - l) - 30, h - (b - t) - 30, w, h], fill=(0, 0, 0, 200))
    d.text((w - (r - l) - 15, h - (b - t) - 22), text, font=f, fill=WHITE)


def make(name, outname, marks, title):
    im = Image.open(f"{src}/{name}").convert("RGBA")
    assert abs(im.size[0]-1500) < 5 and abs(im.size[1]-2000) < 5, im.size
    ov = Image.new("RGBA", im.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    label(d, (30, 25), title, WHITE, 44)
    for m in marks:
        label(d, *m)
    footer(d, *im.size, f"kiln-control {version} | photo 26 Sep 2026")
    Image.alpha_composite(im, ov).convert("RGB").save(f"{out}/{outname}", quality=88)
    print(f"{out}/{outname}")


make("relays.jpg", "relays_annotated.jpg", [
    ((560, 540), "COIL: 12 VDC\n(Deltrol 275F102C12D)", YEL, 44, [(450, 1085)]),
    ((40, 1960 - 330), "THIN PINK = coil wires\n(2 per relay, looped\nrelay to relay)", PINK, 44,
     [(625, 1505), (830, 1465), (1040, 1400)]),
    ((760, 1760), "THICK BRAIDED = 240 V\nelement contacts.\nLEAVE ALONE", RED, 44, [(700, 1600), (1000, 1620)]),
    ((1000, 1240), "white 1-6: painted on\nbefore us, NOT relay no.", WHITE, 36, [(1110, 1110)]),
], "3 relays, one per phase")

make("coilbox.jpg", "coilbox_annotated.jpg", [
    ((40, 120), "pink coil loops at\nthe relay terminals", PINK, 44, [(720, 440), (905, 460), (1245, 470)]),
    ((60, 1460), "OLD transformer\n~24 VAC, ~2.4 VA\nRETIRED", CYAN, 40, [(470, 1230)]),
    ((900, 1440), "OLD board S6KISSKM\nRETIRED", CYAN, 40, [(1120, 1760)]),
    ((850, 1235), "240 V blocks: leave", RED, 36, [(1130, 760), (1150, 1000)]),
], "Control box, as found")

make("uln2003.jpg", "uln2003_annotated.jpg", [
    ((60, 150), "5-pin JST (to coils)\npin 5 = +12 V -> coil + loop\npins 1-3 = OUT1-3 -> coil - loop\n(pin 5 found by continuity\nto the + header pin)", WHITE, 40, [(590, 580)]),
    ((180, 1560), "IN1 + IN2 + IN3 tied\n-> ESP GPIO39", YEL, 46, [(525, 1130), (620, 1130), (715, 1130)]),
    ((830, 1700), "-  <- PSU -  AND  ESP GND", CYAN, 40, [(1310, 945)]),
    ((830, 1480), "+  <- 12 V PSU + (via 1-2 A fuse)", RED, 40, [(1300, 865)]),
    ((1050, 140), "jumper ON\n(flyback diodes)", CYAN, 38, [(1295, 680)]),
], "ULN2003 driver board")


# Close-up of the coil terminals. a/b is a GUESS from the photo: it assumes each relay's left coil
# terminal sits on one loop and its right one on the other. Which loop is + was never recorded.
def make_terminals(name, outname, crop, pts):
    im = Image.open(f"{src}/{name}").convert("RGBA")
    ov = Image.new("RGBA", im.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    f = F(34)
    for text, (x, y), col in pts:
        if "hidden" not in text:  # a hidden terminal gets a note, not a circle on the wrong wire
            d.ellipse([x - 22, y - 22, x + 22, y + 22], outline=(0, 0, 0), width=10)
            d.ellipse([x - 22, y - 22, x + 22, y + 22], outline=col, width=5)
        l, t, r, b = d.textbbox((0, 0), text, font=f)
        d.rectangle([x - (r - l) / 2 - 8, y + 30, x + (r - l) / 2 + 8, y + 74], fill=(0, 0, 0, 225))
        d.text((x - (r - l) / 2, y + 32), text, font=f, fill=col)
    im = Image.alpha_composite(im, ov).crop(crop)
    w, h = im.size
    im = im.resize((w * 3 // 2, h * 3 // 2))
    w, h = im.size
    ov = Image.new("RGBA", im.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    label(d, (25, 20), "Coil terminals: a / b loops are a GUESS", YEL, 40)
    label(d, (25, 85), "Which loop is + was not recorded. Before wiring: meter from\n"
                       "JST pin 5 (+) and from ULN OUT1-3 (-) to each terminal.", WHITE, 30)
    footer(d, w, h, f"kiln-control {version} | photo 26 Sep 2026")
    Image.alpha_composite(im, ov).convert("RGB").save(f"{out}/{outname}", quality=88)
    print(f"{out}/{outname}")


A, B, Q = (255, 140, 0), (0, 220, 255), (255, 80, 200)
make_terminals("coilbox.jpg", "coil_terminals_guess.jpg", (350, 150, 1500, 700), [
    ("R1 b?", (713, 430), B), ("R1 a?: hidden behind braid", (650, 520), Q),
    ("R2 a?", (880, 452), A), ("R2 b?", (1073, 452), B),
    ("R3 a?", (1233, 445), A), ("R3 b?", (1427, 445), B),
])
