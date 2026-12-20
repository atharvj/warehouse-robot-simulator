"""Project floor-level SDF collision boxes into map coordinates (world metres)."""
import json
from pathlib import Path

from PIL import Image, ImageDraw


def generate(link):
    image = Image.new('L', (320, 280), 254)
    draw = ImageDraw.Draw(image)
    bounds = []
    for collision in link.findall('collision'):
        x, y, z, *_ = map(float, collision.findtext('pose').split())
        w, h, depth = map(float, collision.findtext('geometry/box/size').split())
        if z + depth/2 <= 0 or z - depth/2 > .48:
            continue
        left, right = x-w/2, x+w/2
        bottom, top = y-h/2, y+h/2
        bounds.append([left, bottom, right, top])
        # Map origin is bottom left. PGM rows start at the top.
        draw.rectangle((round((left+8)*20), round((7-top)*20),
                        round((right+8)*20)-1, round((7-bottom)*20)-1), fill=0)
    image.save('/tmp/depot.pgm')
    Path('/tmp/geometry.json').write_text(json.dumps(bounds))
    Path('/tmp/depot.yaml').write_text("""image: depot.pgm
resolution: 0.05
origin: [-8.0, -7.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
""")
