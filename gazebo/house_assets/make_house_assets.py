"""Make the brick and lawn textures and meshes for world3.sdf.

    python3 gazebo/house_assets/make_house_assets.py

Writes, next to this script:
  brick.png         1 m x 1 m of brickwork (repeats seamlessly)
  grass.png         2 m x 2 m of lawn (repeats seamlessly)
  house_bricks.obj  a skin of brick 5 mm outside the house's outside walls,
                    with holes for the windows and the front door
  lawn.obj          a large lawn around the house, at ground level
  *.mtl             their materials, which name the textures

The meshes' texture coordinates are in metres (divided by the size each
texture covers), so bricks and grass come out the same size everywhere,
however big each piece of wall is. Gazebo would stretch a texture over each
face of a box instead. Keep the wall and window positions here in step with
world3.sdf.
"""
import os
import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
rng = np.random.default_rng(3)

# ------------------------------------------------------------------ textures
def brick_texture(size=512):
    """1 m square: 4 bricks across (25 cm each with mortar), 14 courses
    (about 7 cm each), alternate courses offset by half a brick."""
    mortar = np.array([200, 196, 186], float)
    img = np.zeros((size, size, 3))
    img[:] = mortar
    courses, per_row = 14, 4
    course_h = size / courses
    brick_w = size / per_row
    joint = max(2, int(size * 0.010))      # 1 cm mortar joints
    for row in range(courses):
        y0 = int(round(row * course_h))
        y1 = int(round((row + 1) * course_h)) - joint
        offset = (brick_w / 2) * (row % 2)
        for col in range(-1, per_row + 1):
            x0 = int(round(col * brick_w + offset))
            x1 = int(round((col + 1) * brick_w + offset)) - joint
            base = np.array([150, 62, 45], float) * rng.uniform(0.8, 1.15) \
                + rng.normal(0, 8, 3)
            for x in range(x0, x1):
                img[y0:y1, x % size] = base
    # Grain: speckle each brick a little.
    img += rng.normal(0, 7, img.shape)
    return Image.fromarray(np.clip(img, 0, 255).astype(np.uint8))

def grass_texture(size=512):
    """2 m square of lawn. Random noise, filtered in the frequency domain so
    it has patches at a few sizes (and repeats seamlessly, since an FFT
    treats the image as wrapping round), plus fine speckle for blades."""
    fy = np.fft.fftfreq(size)[:, None]
    fx = np.fft.fftfreq(size)[None, :]
    radius = np.hypot(fx, fy) + 1e-6
    img = np.zeros((size, size))
    for wavelength, weight in ((size / 3, 0.45), (size / 12, 0.35), (size / 48, 0.2)):
        spectrum = np.fft.fft2(rng.normal(size=(size, size)))
        band = np.exp(-((radius * wavelength - 1.0) ** 2) * 2.0)   # around 1/wavelength
        layer = np.real(np.fft.ifft2(spectrum * band))
        img += weight * layer / layer.std()
    img += 0.6 * rng.normal(size=(size, size))       # blades
    img = (img - img.min()) / (img.max() - img.min())
    dark, light = np.array([40, 84, 30]), np.array([110, 164, 66])
    rgb = dark + (light - dark) * img[..., None]
    return Image.fromarray(rgb.astype(np.uint8))

# ------------------------------------------------------------------ meshes
class Obj:
    def __init__(self):
        self.v, self.vt, self.vn, self.f = [], [], [], []

    def quad(self, corners, uvs, normal):
        """Four corners, anticlockwise seen from the front (normal side)."""
        base_v, base_t = len(self.v), len(self.vt)
        self.v += corners
        self.vt += uvs
        self.vn.append(normal)
        n = len(self.vn)
        self.f.append([(base_v + i + 1, base_t + i + 1, n) for i in range(4)])

    def save(self, path, comment, texture):
        """Write the mesh, and a material file next to it that uses `texture`
        (an image in the same folder), so Gazebo finds the image wherever the
        folder is."""
        name = os.path.splitext(os.path.basename(path))[0]
        with open(os.path.splitext(path)[0] + ".mtl", "w") as out:
            out.write(f"# Made by make_house_assets.py\nnewmtl {name}\n"
                      "Ka 1 1 1\nKd 1 1 1\nKs 0.05 0.05 0.05\nNs 10\n"
                      f"map_Kd {texture}\n")
        with open(path, "w") as out:
            out.write(f"# {comment}\n# Made by make_house_assets.py\n")
            out.write(f"mtllib {name}.mtl\nusemtl {name}\n")
            for x, y, z in self.v:
                out.write(f"v {x:.4f} {y:.4f} {z:.4f}\n")
            for u, w in self.vt:
                out.write(f"vt {u:.4f} {w:.4f}\n")
            for x, y, z in self.vn:
                out.write(f"vn {x:g} {y:g} {z:g}\n")
            for face in self.f:
                out.write("f " + " ".join(f"{a}/{b}/{c}" for a, b, c in face) + "\n")

WALL_HEIGHT = 2.5
SILL, TOP = 0.9, 2.1                 # window openings
DOOR_HEIGHT = 2.05
SKIN = 0.005                         # metres outside the wall face
BRICK_TILE = 1.0                     # metres covered by brick.png

# Outside faces of the outer walls (world3.sdf: walls 0.3 m thick, centred on
# x = -3, x = 9, y = -2.5, y = 6.5), and their openings: (from, to, bottom, top)
# along the wall. "right" is which way is to your right, looking at the wall
# from outside, so the texture isn't mirrored.
walls = [
    # name,  fixed coordinate, axis along, extent, right sign, normal, openings
    ("south", -2.65 - SKIN, "x", (-3.15, 9.15), +1, (0, -1, 0),
     [(-1.0, 1.0, SILL, TOP), (5.3, 6.7, SILL, TOP)]),
    ("north", 6.65 + SKIN, "x", (-3.15, 9.15), -1, (0, 1, 0),
     [(7.15, 8.45, SILL, TOP)]),
    ("west", -3.15 - SKIN, "y", (-2.65, 6.65), -1, (-1, 0, 0),
     [(-0.45, 0.45, 0.0, DOOR_HEIGHT), (3.0, 4.2, SILL, TOP)]),
    ("east", 9.15 + SKIN, "y", (-2.65, 6.65), +1, (1, 0, 0),
     [(-1.6, 0.4, SILL, TOP), (4.2, 5.4, SILL, TOP)]),
]

def wall_rectangles(start, end, openings):
    """The wall face as rectangles (along0, along1, z0, z1) round the openings."""
    rects, pos = [], start
    for a, b, z0, z1 in sorted(openings):
        rects.append((pos, a, 0.0, WALL_HEIGHT))
        if z0 > 0:
            rects.append((a, b, 0.0, z0))
        rects.append((a, b, z1, WALL_HEIGHT))
        pos = b
    rects.append((pos, end, 0.0, WALL_HEIGHT))
    return [r for r in rects if r[1] - r[0] > 1e-6 and r[3] - r[2] > 1e-6]

def house_bricks():
    mesh = Obj()
    for name, fixed, axis, (start, end), right, normal, openings in walls:
        for a0, a1, z0, z1 in wall_rectangles(start, end, openings):
            # Corners left-bottom, right-bottom, right-top, left-top as seen
            # from outside: "left" is the end that's further against `right`.
            left, rgt = (a0, a1) if right > 0 else (a1, a0)
            def point(along, z):
                return (along, fixed, z) if axis == "x" else (fixed, along, z)
            corners = [point(left, z0), point(rgt, z0), point(rgt, z1), point(left, z1)]
            uvs = [(right * c / BRICK_TILE, z / BRICK_TILE)
                   for c, z in ((left, z0), (rgt, z0), (rgt, z1), (left, z1))]
            mesh.quad(corners, uvs, normal)
    return mesh

def lawn(half=40.0, centre=(2.0, 2.0), tile=2.0):
    mesh = Obj()
    cx, cy = centre
    x0, x1, y0, y1 = cx - half, cx + half, cy - half, cy + half
    corners = [(x0, y0, 0.0), (x1, y0, 0.0), (x1, y1, 0.0), (x0, y1, 0.0)]
    mesh.quad(corners, [(x / tile, y / tile) for x, y, _ in corners], (0, 0, 1))
    return mesh

if __name__ == "__main__":
    brick_texture().save(os.path.join(HERE, "brick.png"))
    grass_texture().save(os.path.join(HERE, "grass.png"))
    house_bricks().save(os.path.join(HERE, "house_bricks.obj"),
                        "Brick skin on the outside walls of world3's house", "brick.png")
    lawn().save(os.path.join(HERE, "lawn.obj"), "Lawn around world3's house", "grass.png")
    print("Wrote brick.png, grass.png, house_bricks.obj/.mtl, lawn.obj/.mtl")
