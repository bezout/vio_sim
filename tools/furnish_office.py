"""Append detail to the original VIOMESH2 office export, then bake its light maps."""
import argparse
import math
import shutil
import struct
import subprocess
from pathlib import Path
from random import Random

import numpy as np
from office_photos import OfficePhotos
from office_textures import ATLAS, GRID, PIXELS_PER_METER, read_grid, update_layers
from PIL import Image, ImageDraw, ImageFilter, ImageFont

X, Y, Z = np.eye(3)
INK = "#26333c"
OAK = "#ba8352"
TEAL = "#24646b"
RUST = "#cb5536"
PAPER = "#efe8d5"


def prints():
    """Alpine panorama, lens diagram and a lunar phase chart."""
    atlas = Image.new("RGB", (1536, 1152), PAPER)
    d = ImageDraw.Draw(atlas)
    rng = Random(53)
    d.rectangle((30, 30, 1505, 550), "#e8caa0")
    d.ellipse((944, 70, 1164, 290), "#e66442")
    for layer, color in enumerate(("#c57256", "#915360", "#524259", "#244955", "#152f37")):
        ridge = []
        for x in range(30, 1506, 5):
            y = 237 + layer*62 + sum(85/k*math.sin(x*k/140+layer*7+k) for k in (1, 3, 7, 17))
            ridge.append((x, min(550, int(y+rng.uniform(-6, 6)))))
        d.polygon(ridge+[(1505, 550), (30, 550)], color)
    d.text((34, 562), "A L P E S    /    4 5 ° N", INK, font=ImageFont.truetype("DejaVuSans-Bold.ttf", 33))
    d.text((1150, 568), "MASSIF DE LA CHARTREUSE", INK, font=ImageFont.truetype("DejaVuSansMono.ttf", 23))
    d.rectangle((0, 630, 1535, 1151), "#153d50")
    for x in range(0, 1536, 32):
        d.line((x, 630, x, 1152), "#265064")
    for y in range(630, 1152, 32):
        d.line((0, y, 1536, y), "#265064")
    for x, radius in [(240, 196), (595, 130), (765, 113), (946, 150), (1120, 137)]:
        for r in range(radius-30, radius, 10):
            d.ellipse((x-r*.45, 896-r, x+r*.45, 896+r), outline=PAPER, width=3)
    for offset in range(-150, 151, 50):
        d.line([(30, 896+offset), (240, 896+offset), (690, 896-offset*.3),
                (1120, 896-offset*.65), (1390, 896)], "#ffb460", 4)
    d.rectangle((1388, 756, 1410, 1036), PAPER)
    # Fit three prints in one native-size layer, prefiltering the line art.
    atlas.paste(atlas.resize((1536, 780), Image.Resampling.LANCZOS))
    d = ImageDraw.Draw(atlas)
    d.rectangle((0,780,1535,1151), "#19343a")
    for i in range(420):
        x,y = rng.randrange(1536),rng.randrange(780,1152)
        d.ellipse((x,y,x+2,y+2), "#9ebbb6")
    for i in range(7):
        x = 138+i*210
        phase = (i+1)*math.pi/4
        d.ellipse((x-86,868,x+86,1040), "#304f52", outline="#9ebbb6", width=2)
        for j in range(-82,83):
            r = math.sqrt(82**2-j*j)
            side = 1 if i < 4 else -1
            d.line((x+side*r,954+j,x+side*r*math.cos(phase),954+j), "#f6d395")
        d.text((x-26,1070), f"{(i+1)*3:02d} d", PAPER, font=ImageFont.truetype("DejaVuSansMono.ttf", 22))
    return atlas


class Office:
    def __init__(self, source):
        data = (source/"office.mesh").read_bytes()
        magic, self.n, nt, ng, nm, textures = struct.unpack_from("<8s5I", data)
        if magic != b"VIOMESH2" or textures != 7:
            raise ValueError("Expected the original office export before furnishing")
        pos = 28
        self.parts = []
        for size in (20*self.n, 16*nt, 4*ng, 12*nm, 4*self.n):
            self.parts.append(bytearray(data[pos:pos+size]))
            pos += size
        self.palette = bytearray((source/"materials.rgb").read_bytes())
        if pos != len(data) or len(self.palette) != 3*nm:
            raise ValueError("Invalid office mesh or palette size")
        self.materials = {}

    def surface(self, points, faces, color, gain, uv=None):
        vertices, triangles, groups, materials, lights = self.parts
        if color not in self.materials:
            self.materials[color] = len(materials)//12
            texture = color if isinstance(color, int) else -1
            rgb = bytes.fromhex(color[1:]) if texture < 0 else bytes([255]*3)
            self.palette.extend(rgb)
            materials.extend(struct.pack("<iff", texture, np.dot(list(rgb), [.299,.587,.114]), 0))
        group = len(groups)//4
        groups.extend(struct.pack("<I", self.materials[color]))
        for i, point in enumerate(points):
            vertices.extend(struct.pack("<5f", *point, *(uv[i] if uv else (0,0))))
        for a,b,c in faces:
            triangles.extend(struct.pack("<4I", self.n+a, self.n+b, self.n+c, group))
        lights.extend(struct.pack(f"<{len(points)}f", *gain))
        self.n += len(points)

    def panel(self, center, right, up, texture, bounds=(0,0,1,1)):
        a,b,c,d = bounds
        points = [center+i*right/2+j*up/2 for i,j in [(-1,-1),(1,-1),(1,1),(-1,1)]]
        self.surface(points, [(0,1,2),(0,2,3)], texture, [.92,.92,1,1], [(a,d),(c,d),(c,b),(a,b)])

    def box(self, center, size, color):
        points, faces, gain = [], [], []
        for axis in range(3):
            u,v,n = np.roll(np.diag(size), -axis, axis=0)
            for sign in (-1,1):
                k = len(points)
                for i,j in [(-1,-1),(1,-1),(1,1),(-1,1)]:
                    delta = (i*u+j*sign*v+sign*n)/2
                    points.append(center+delta)
                    gain.append((.64 if sign<0 else 1.04) if axis==0 else .82+.06*axis+.14*delta[2])
                faces.extend([(k,k+1,k+2),(k,k+2,k+3)])
        self.surface(points, faces, color, gain)

    def books(self, x, y, z, count):
        for i in range(count):
            center = np.array([x+.01*(i%2), y+.014*(i%3), z+.017])
            self.box(center, (.24,.17,.034), [TEAL,RUST,INK,OAK][i%4])
            self.box(center+.005*X, (.233,.172,.024), PAPER)
            z += .034

    def plant(self, x, y, z, scale):
        base = np.array([x,y,z])
        rng = Random(x+y)
        rings = [(0,.072),(.15,.098),(.15,.083),(.127,.083)]
        points, faces, gain = [], [], []
        for j,(h,r) in enumerate(rings):
            for i in range(24):
                angle = math.pi*i/12
                points.append(base+scale*np.array([r*math.cos(angle),r*math.sin(angle),h]))
                gain.append([.62,.94,1.,.53][j]+.1*math.sin(angle))
                if j:
                    a,b = 24*j+i,24*j+(i+1)%24
                    faces.extend([(a-24,b-24,a),(a,b-24,b)])
        self.surface(points, faces, "#bf6746", gain)
        self.surface(points[-24:], [(0,i,i+1) for i in range(1,23)], "#392d22", [.75]*24)
        for i in range(34):
            a = i*2.4
            out,side = np.array([math.cos(a),math.sin(a),0]),np.array([-math.sin(a),math.cos(a),0])
            r = rng.uniform(.06,.245)
            h = .46-r+rng.uniform(-.06,.08)
            points, faces, gain = [], [], []
            for j in range(7):
                t = j/6
                w = .035*math.sin(math.pi*t)**.7+.001
                for s in (-1,0,1):
                    points.append(base+scale*(out*r*t+side*s*w+Z*(.125+h*t*(1.9-t)-abs(s)*w*.45)))
                    gain.append(.54+.51*t+.12*s)
                if j:
                    for k in (3*j,3*j+1):
                        faces.extend([(k-3,k-2,k),(k,k-2,k+1)])
            self.surface(points, faces, rng.choice(["#56823e","#8eab4a","#357151","#467a39"]), gain)

    def calibration_board(self):
        # Replace the survey photo UVs on the existing two triangles. Keep
        # their winding, surface ID, centre and lighting. Right = +Y, up = +Z.
        vertices, triangles, groups, materials, _ = self.parts
        faces = np.frombuffer(triangles, "<u4").reshape(-1, 4)

        table = np.frombuffer(groups, "<u4")
        mesh = np.frombuffer(vertices, "<f4").reshape(-1, 5)
        grid = read_grid()
        pitch = grid["tag_size_m"] + grid["gap_m"]
        axes = np.array([grid["right"], grid["down"]])
        span = np.array([grid["cols"], grid["rows"]])*pitch
        center = np.array(grid["origin"]) + .5*(span-grid["gap_m"]) @ axes
        # Identify the surveyed panel by its four corners, independent of GLB ordering.
        corners = np.isclose(abs(mesh[:, :3] - center), [0, .54, .41], atol=1e-5).all(axis=1)
        panel = faces[corners[faces[:, :3]].all(axis=1)]
        ids = np.unique(panel[:, :3])
        if len(panel) != 2 or len(ids) != 4 or len(np.unique(panel[:, 3])) != 1:
            raise ValueError("Expected one calibration board in the office export")
        group = panel[0, 3]
        material = table[group]
        if np.count_nonzero(table == material) != 1 or np.count_nonzero(faces[:, 3] == group) != 2:
            raise ValueError("Board must have a dedicated surface and material")
        panel_xy = np.sign((mesh[ids, :3]-center) @ axes.T)*(.5*span)
        mesh[ids, :3] = center + panel_xy @ axes
        mesh[ids, 3:] = .5 + panel_xy * PIXELS_PER_METER / ATLAS
        struct.pack_into("<i", materials, int(material)*12, 8)

    def furnish(self):
        self.calibration_board()
        # The long wall, the front and back of the divider and the workshop.
        for center,right,w,h,top,bottom in [
                ((-3.57,1.97,1.70),Y,1.47,.60,0,414),
                ((-2.14,6.046,1.77),X,1.73,.59,428,779),
                ((3.57,9.52,1.80),-Y,1.54,.52,781,1151)]:
            center = np.array(center)
            normal = np.cross(right,Z)
            self.box(center, abs(right)*w+abs(normal)*.05+Z*h, INK)
            self.panel(center+normal*.026, right*(w-.025), Z*(h-.025), 7, (0,top/1152,1,bottom/1152))
        # Pinboard with reference photos from the office survey.
        for center,right,order in [((-3.57,5.16,1.79),Y,[0,2,1]),((-2.08,7.355,1.64),-X,[2,1,0])]:
            center = np.array(center)
            n = np.cross(right,Z)
            self.box(center, abs(right)*1.21+abs(n)*.05+Z*.67, OAK)
            self.panel(center+n*.026, right*1.16, Z*.62, "#455457")
            for i,photo in enumerate(order):
                p = center+n*.029+right*((i-1)*.369)+Z*(.084+.035*(i%2))
                self.panel(p, right*.333, Z*.27, PAPER)
                self.panel(p+n*.001+Z*.009, right*.307, Z*.23, photo)
                for j,col in enumerate([RUST,PAPER,"#dfa942",TEAL]):
                    self.panel(p+right*(j-1.5)*.084-Z*.259, right*.072, Z*.093, col)
        for x,y,z,s in [(-3.24,2.597,.74,.92),(-.78,5.75,.74,1.03),(-3.18,7.77,.74,1.24),
                        (1.14,8.73,.736,.92),(3.16,7.85,.74,.87),(-2.51,13.07,.74,1.16)]:
            self.plant(x,y,z,s)
        for x,y,z,count in [(-2.89,1.40,.74,3),(-1.25,5.42,.74,2),(-3.12,3.55,.74,2),
                            (-1.20,7.91,.74,4),(1.15,8.27,.736,3),(3.14,8.12,.74,2)]:
            self.books(x,y,z,count)
        for x,y,w,h in [(-2.96,1.99,.36,.83),(-1.88,5.47,.94,.39),(-2.34,8.01,.92,.35),(2.15,8,.95,.4)]:
            self.box(np.array([x,y,.741]), (w,h,.002), "#44535a")

    def save(self, output):
        vertices, triangles, groups, materials, lights = self.parts
        header = struct.pack("<8s5I", b"VIOMESH2", self.n, len(triangles)//16, len(groups)//4, len(materials)//12, 9)
        (output/"office.mesh").write_bytes(header+b"".join(self.parts))
        (output/"materials.rgb").write_bytes(self.palette)
        if (output/GRID.name).resolve() != GRID:
            shutil.copyfile(GRID, output/GRID.name)
        prints().save(output/"rgb_7.png")


def refine_floor(office, lit):
    # Recover the original plank layout. Use the full-resolution photo strips
    # for the high frequencies and keep the original contact shadow bake.
    vertices, triangles, groups, materials, _ = office.parts
    xyz = np.frombuffer(vertices, "<f4").reshape(-1,5)[:, :3]
    faces = np.frombuffer(triangles, "<u4").reshape(-1,4)
    layers = np.frombuffer(materials, "<i4").reshape(-1,3)[:, 0]
    plank = layers[np.frombuffer(groups, "<u4")[faces[:, 3]]] == 4
    photos = OfficePhotos(Path(__file__).resolve().parents[1]/"assets/textures/xvisio_office", 0, None)
    photos.add_shadows("Parquet_chene_photo", xyz, faces[plank, :3])
    detail = photos.parquet("RGB", 2)
    smooth = detail.resize(lit.size, Image.Resampling.LANCZOS).resize(detail.size, Image.Resampling.BICUBIC)
    base = lit.resize(detail.size, Image.Resampling.BICUBIC)
    pixels = np.asarray(base, dtype=np.int16) + np.asarray(detail, dtype=np.int16) - np.asarray(smooth)
    return Image.fromarray(np.clip(pixels, 0, 255).astype("uint8"))


def illuminate(source, output, tool, office):
    # Atlas coordinates match OfficePhotos. v cross u points into the room.
    receivers = [
        (4,(0,0,1500,808),(-3.6,0,.005),13.4*Y,7.2*X),
        (5,(0,0,750,404),(-3.6,0,.74),13.4*Y,7.2*X),
        (3,(2,680,1496,220),(-3.6,0,2.7),13.4*Y,-2.7*Z),
        (3,(2,908,1496,220),(3.6,13.4,2.7),-13.4*Y,-2.7*Z),
        (3,(2,2,620,296),(-3.6,6.075,2.7),3.18*X,-2.7*Z),
        (3,(866,2,620,296),(-.42,7.325,2.7),-3.18*X,-2.7*Z),
        (3,(622,2,244,296),(-.42,6.075,2.7),1.25*Y,-2.7*Z)]
    jobs = []
    for _,(_,_,w,h),p,u,v in receivers:
        jobs.append(" ".join(map(str, [w//2,h//2,*p,*u,*v])))
    raw = subprocess.check_output([tool, output/"office.mesh"], input="\n".join(jobs).encode())
    images = {i:Image.open(source/f"rgb_{i}.png").convert("RGB") for i in [3,4,5]}
    pos = 0
    for layer,(x,y,w,h),p,u,v in receivers:
        size = w*h//4
        ao = Image.frombytes("L", (w//2,h//2), raw[pos:pos+size])
        pos += size
        visibility = np.asarray(ao.filter(ImageFilter.GaussianBlur(1.05)).resize((w,h)))/255.
        photo = np.asarray(images[layer].crop((x,y,x+w,y+h)))
        # Warm ceiling panels transition to cooler daylight by the windows.
        distance = p[1]+u[1]*(np.arange(w)+.5)/w
        daylight = np.exp(-np.minimum(distance,13.4-distance)/1.8)
        warm = np.array([1.13,1.08,1.01])
        cool = np.array([1.02,1.10,1.20])
        tint = warm+(cool-warm)*daylight[:,None]
        lit = photo*visibility[:,:,None]*tint
        if u[1] < 0:
            lit = lit[:, ::-1]
        images[layer].paste(Image.fromarray(np.clip(lit,0,255).astype('uint8')), (x,y))
    images[4] = refine_floor(office, images[4])
    for i,photo in images.items():
        photo.save(output/f"rgb_{i}.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("occlusion_tool", type=Path)
    args = parser.parse_args()
    if args.source.resolve() == args.output.resolve():
        parser.error("Use a separate output directory to preserve the original bake")
    office = Office(args.source)
    office.furnish()
    args.output.mkdir(parents=True, exist_ok=True)
    for layer in (0,1,2,6):
        shutil.copyfile(args.source/f"rgb_{layer}.png", args.output/f"rgb_{layer}.png")
    office.save(args.output)
    illuminate(args.source, args.output, args.occlusion_tool.resolve(), office)
    update_layers(args.output, check=False)
