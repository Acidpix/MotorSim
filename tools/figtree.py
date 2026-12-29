"""Builds the bundled Figtree files (the typeface of the web site) from the variable font of the Figtree project.

egui neither picks a weight in a variable font nor applies OpenType features, so each weight is cut out as a static
file, the tabular digits are written into the character map (numbers that change on screen then keep their width)
and a figure space as wide as a digit is added (padding of numbers). Run from the repository root (needs
fontTools), with the variable file of https://github.com/google/fonts/tree/main/ofl/figtree:

    python tools/figtree.py "Figtree[wght].ttf"
"""
import sys

from fontTools.pens.ttGlyphPen import TTGlyphPen
from fontTools.ttLib import TTFont
from fontTools.varLib.instancer import instantiateVariableFont

NAMES = ["zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine"]
for style, weight in (("Light", 300), ("Regular", 400), ("Medium", 500), ("SemiBold", 600)):
    font = instantiateVariableFont(TTFont(sys.argv[1]), {"wght": weight})
    for table in font["cmap"].tables:
        if table.isUnicode():
            for digit, name in enumerate(NAMES):
                if ord("0") + digit in table.cmap:
                    table.cmap[ord("0") + digit] = f"{name}.tf"
    widths = {font["hmtx"][f"{name}.tf"][0] for name in NAMES}
    assert len(widths) == 1, widths
    width = widths.pop()
    # An empty glyph for the figure space.
    order = font.getGlyphOrder()
    font["glyf"]["figurespace"] = TTGlyphPen(None).glyph()
    font.setGlyphOrder(order if "figurespace" in order else order + ["figurespace"])
    font["hmtx"]["figurespace"] = (width, 0)
    for table in font["cmap"].tables:
        if table.isUnicode():
            table.cmap[0x2007] = "figurespace"
    path = f"crates/app/assets/fonts/Figtree-{style}.ttf"
    font.save(path)
    print(path, "digit width", width)
