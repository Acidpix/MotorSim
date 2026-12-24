"""Maps the digits of the bundled Inter files to their tabular (equal width) glyphs.

egui does not apply OpenType features, so the `tnum` substitution is written into the character map:
numbers that change on screen then keep their width. Run from the repository root (needs fontTools).
"""
from fontTools.ttLib import TTFont

NAMES = ["zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine"]
for style in ("Regular", "SemiBold"):
    path = f"crates/app/assets/fonts/Inter-{style}.ttf"
    font = TTFont(path)
    for table in font["cmap"].tables:
        if table.isUnicode():
            for digit, name in enumerate(NAMES):
                if ord("0") + digit in table.cmap:
                    table.cmap[ord("0") + digit] = f"{name}.tf"
    widths = {font["hmtx"][font.getBestCmap()[ord("0") + d]][0] for d in range(10)}
    assert len(widths) == 1, widths
    # Figure space (padding of numbers) as wide as a digit.
    space = font.getBestCmap()[0x2007]
    font["hmtx"][space] = (widths.copy().pop(), font["hmtx"][space][1])
    font.save(path)
    print(path, "digit width", widths)
