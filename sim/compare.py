"""Score a completed survey against a separately regenerated reference."""
from pathlib import Path
from PIL import Image, ImageFilter, ImageChops
import sys
import yaml

from world import warehouse


def compare(filename):
    # Only now build the geometric reference. No SLAM or AMCL nodes run here.
    Path('/tmp/empty.sdf').write_text('<sdf><model name="unused"/></sdf>')
    warehouse('/tmp/empty.sdf', None)
    reference = Image.open('/tmp/depot.pgm')
    meta = yaml.safe_load(filename.read_text())
    x, y, yaw = meta['origin']
    assert meta['resolution'] == .05 and yaw == 0
    mapped = Image.new('L', reference.size, 205)
    patch = Image.open(filename.parent / meta['image'])
    mapped.paste(patch, (round((x+8)*20), round((7-y)*20)-patch.height))

    def count(mask):
        return mask.histogram()[255]

    known = mapped.point(lambda p: 255 if p != 205 else 0)
    occupied = mapped.point(lambda p: 255 if p == 0 else 0)
    solid = reference.point(lambda p: 255 if p == 0 else 0)
    free = ImageChops.invert(solid)
    # LiDAR sees exposed surfaces, not the occupied interior of crates.
    edge = ImageChops.multiply(solid, free.filter(ImageFilter.MaxFilter(3)))
    for name, mask, target in [('free coverage', free, known),
                               ('occupied precision', occupied, solid.filter(ImageFilter.MaxFilter(5))),
                               ('surface recall', edge, occupied.filter(ImageFilter.MaxFilter(5)))]:
        hits = count(ImageChops.multiply(mask, target))
        print(name, hits, count(mask), hits/count(mask))


if __name__ == '__main__':
    compare(Path(sys.argv[1]))
