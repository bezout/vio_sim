"""Bake the rectified office photographs onto the full Blender model, in metres."""
from pathlib import Path
from random import Random
from PIL import Image, ImageChops, ImageDraw, ImageFilter
from office_lighting import triangle_normal


RACK_SIDES = {"Prop_translucent_storage_polymer": (166, (161,174,180)),
              "Prop_kraft_cardboard": (130, (161,128,92)),
              "Prop_pale_cardboard": (157, (180,154,121)),
              "Prop_dark_cardboard": (100, (134,95,66)),
              "Prop_blue_box": (76, (49,86,126))}


def shade(photo, gain):
    if photo.mode == "RGB":
        gain = gain.convert("RGB")
    return ImageChops.multiply(photo, gain)


class ContactShadows:
    """Project nearby triangles onto a receiver. Distant silhouettes cast softer shadows."""

    def __init__(self, size, project):
        self.size = size
        self.project = project
        self.bands = [Image.new("L", size) for _ in range(3)]
        self.draw = [ImageDraw.Draw(mask) for mask in self.bands]

    def project_mesh(self, points, indices):
        projected = [self.project(*p) for p in points]
        if min(depth for _, _, depth in projected) > 1.65:
            return
        for triangle in indices:
            corners = [projected[i] for i in triangle]
            depth = sum(p[2] for p in corners) / 3
            if .01 < depth < 1.65:
                band = 0 if depth < .14 else 1 if depth < .6 else 2
                self.draw[band].polygon([(x, y) for x, y, _ in corners], fill=255)

    def apply(self, photo):
        for mask, radius, strength in zip(self.bands, (2, 6, 14), (.29, .20, .14)):
            gain = mask.filter(ImageFilter.GaussianBlur(radius)).point(lambda p: 255 - strength*p)
            photo = shade(photo, gain.resize(photo.size, Image.Resampling.BILINEAR))
        return photo


class OfficePhotos:
    # Each entry occupies its own rectangle. Half-texel insets in atlas_uv
    # keep bilinear samples on the photographed surface at polygon boundaries.
    ATLAS_SIZE = (1536, 1152)
    ATLAS_PHOTOS = {
        "windows_meeting": (1010, 490, 120, 172),
        "windows_workshop": (1134, 490, 120, 172),
        "whiteboard": (0, 304, 416, 268),
        "workbench": (420, 304, 400, 200),
        "monitor": (824, 304, 320, 180),
        "terminal": (1148, 304, 320, 180),
        "ceiling": (824, 488, 176, 176),
    }

    def __init__(self, directory, first_image, lighting):
        self.directory = directory
        self.first_image = first_image
        self.lighting = lighting
        self.planks = set()
        self.rects = self.ATLAS_PHOTOS.copy()
        # Receivers are rasterized at 56 pixels/metre. Long axis is Y.
        self.floor = ContactShadows((750, 404), lambda x,y,z: (56*y, 56*(x+3.6), z))
        self.desks = ContactShadows((750, 404), lambda x,y,z: (56*y, 56*(x+3.6), z-.74))
        self.walls = {
            "MUR_GAUCHE": ContactShadows((750, 152), lambda x,y,z: (56*y, 56*(2.7-z), 3.6+x)),
            "COUPE_MUR_DROIT": ContactShadows((750, 152), lambda x,y,z: (56*y, 56*(2.7-z), 3.6-x)),
        }
        for i, name in enumerate(self.walls):
            self.rects[name] = (2, 680 + i*228, 1496, 220)
        # Two faces of the full-height divider behind the desks.
        self.rects.update(front=(2,2,620,296), end=(622,2,244,296), rear=(866,2,620,296))
        self.partition = {
            "front": ContactShadows((178, 152), lambda x,y,z: (56*(x+3.6), 56*(2.7-z), 6.075-y)),
            "rear": ContactShadows((178, 152), lambda x,y,z: (56*(x+3.6), 56*(2.7-z), y-7.325)),
            "end": ContactShadows((70, 152), lambda x,y,z: (56*(y-6.075), 56*(2.7-z), x+.42)),
        }

    def photo(self, name, mode):
        with Image.open(self.directory / (name + ".png")) as im:
            return im.convert(mode)

    def atlas_uv(self, name, u, v):
        x, y, w, h = self.rects[name]
        u = max(0, min(1, u))
        v = max(0, min(1, v))
        return ((x+.5+u*(w-1))/self.ATLAS_SIZE[0], (y+.5+v*(h-1))/self.ATLAS_SIZE[1])

    def add_shadows(self, name, points, indices):
        if name == "Parquet_chene_photo":
            # Each original plank is a rectangular quad split across its diagonal.
            for triangle in indices:
                x,y,_ = zip(*(points[i] for i in triangle))
                self.planks.add((min(x), max(x), min(y), max(y)))
        # Exclude the receiver shells themselves and overhead lights.
        if name.startswith(("PLAFOND", "Parquet_", "Sol_structure", "MUR_", "COUPE_MUR_")):
            return
        self.floor.project_mesh(points, indices)
        if name.startswith(("Clavier", "Moniteur", "Ecran", "Portable", "Casque", "Etui", "Cables_table", "Carton_table")):
            self.desks.project_mesh(points, indices)
        for wall in self.walls.values():
            wall.project_mesh(points, indices)
        if name != "Cloison_pleine_gauche":
            for wall in self.partition.values():
                wall.project_mesh(points, indices)

    def wall_photo(self, atlas, name, receiver, point, normal):
        x,y,w,h = self.rects[name]
        photo = self.photo("wall", atlas.mode).resize((w,h), Image.Resampling.BICUBIC)
        # Bake at roughly ten samples per metre, then interpolate the diffuse field.
        grid = Image.new("L", (max(8,w//10), max(8,h//10)))
        grid.putdata([round(220*self.lighting.gain(point((i+.5)/grid.width,(j+.5)/grid.height),normal))
                      for j in range(grid.height) for i in range(grid.width)])
        light = grid.resize((w,h), Image.Resampling.BICUBIC)
        photo = shade(receiver.apply(photo), light).point(lambda p: p*255/220)
        atlas.paste(photo,(x,y))

    def parquet(self, mode, scale=1):
        rng = Random(31)
        source = self.photo("floor", mode).rotate(90)
        floor = Image.new(mode, (1500*scale,808*scale), 104 if mode=="L" else (129,104,82))
        for x0,x1,y0,y1 in sorted(self.planks):
            left,right = round(y0/13.4*1500), round(y1/13.4*1500)
            top,bottom = round((x0+3.6)/7.2*808), round((x1+3.6)/7.2*808)
            if left >= right or top >= bottom:
                continue
            # Pick a different strip of real wood for each staggered GLB plank.
            # The long axis of the source grain remains parallel to the board.
            w,h = max(1,2*(right-left)), 2*(bottom-top)
            sx,sy = rng.randrange(source.width-w+1), rng.randrange(source.height-h+1)
            strip = source.crop((sx,sy,sx+w,sy+h))
            tone = rng.uniform(.92,1.08)
            floor.paste(strip.resize((scale*(right-left),scale*(bottom-top)),Image.Resampling.LANCZOS)
                        .point(lambda p: p*tone), (scale*left,scale*top))
        return floor

    def finish(self, mode):
        atlas = Image.new(mode, self.ATLAS_SIZE)
        for name, (x, y, width, height) in self.ATLAS_PHOTOS.items():
            im = self.photo(name, mode)
            if name.startswith("windows_"):
                left, right = (.82,.97) if name=="windows_meeting" else (.41,.61)
                im = im.crop((int(left*im.width), int(.04*im.height),
                              int(right*im.width), int(.98*im.height)))
            if name == "workbench":
                # Only the back panel. The lamp, worktop and tools already have geometry.
                w, h = im.size
                im = im.crop((int(.25*w), int(.14*h), int(.78*w), int(.67*h)))
            if name == "ceiling":
                im = im.point(lambda p: .55*p + 133)
            atlas.paste(im.resize((width, height), Image.Resampling.LANCZOS), (x, y))
        for name,wall in self.walls.items():
            nx = 1 if name=="MUR_GAUCHE" else -1
            self.wall_photo(atlas, name, wall, lambda u,v: (-nx*3.6,13.4*u,2.7*(1-v)), (nx,0,0))
        for side in ("front","rear"):
            front = side=="front"
            self.wall_photo(atlas, side, self.partition[side], lambda u,v: (-3.6+3.18*u,6.075 if front else 7.325,2.7*(1-v)),
                            (0,-1 if front else 1,0))
        # Unfold the partition around the aisle end; both bevels meet adjacent texels.
        x,y,w,h = self.rects["rear"]
        atlas.paste(atlas.crop((x,y,x+w,y+h)).transpose(Image.Transpose.FLIP_LEFT_RIGHT),(x,y))
        self.wall_photo(atlas, "end", self.partition["end"], lambda u,v: (-.42,6.075+1.25*u,2.7*(1-v)), (1,0,0))
        furnishings = Image.new(mode, (750, 848))
        top = self.photo("meeting_top", mode)
        # Take a clean laminate sample; the keyboard and cables have their own meshes.
        top = top.crop((0, 0, top.width//3, top.height//2))
        furnishings.paste(self.desks.apply(top.resize(self.desks.size, Image.Resampling.BICUBIC)))
        furnishings.paste(self.photo("rack", mode).resize((440, 440), Image.Resampling.LANCZOS), (0, 408))
        furnishings.paste(self.photo("crate", mode).resize((300, 180), Image.Resampling.LANCZOS), (444, 408))
        for i,(gray,rgb) in enumerate(RACK_SIDES.values()):
            furnishings.paste(gray if mode=="L" else rgb, (448+i*8,610,456+i*8,618))
        exterior_image = "office_exterior.jpg" if mode=="L" else "office_exterior_rgb.jpg"
        with Image.open(Path(__file__).with_name(exterior_image)) as im:
            exterior = im.convert(mode)
        return [atlas, self.floor.apply(self.parquet(mode)), furnishings, exterior]

    def rack_side_uvs(self, material, points, triangles, uv, light):
        # A GLB corner can belong to both the front and a side. Split it at the
        # UV seam while retaining the original group/ID and lighting.
        side_uv = ((452+8*list(RACK_SIDES).index(material))/750,614/848)
        sides = {}
        for j, tri in enumerate(triangles):
            nx,ny,nz = triangle_normal(*(points[i] for i in tri))
            if nx < 0 and nx*nx > 3*(ny*ny+nz*nz):
                continue
            for i in tri:
                if i not in sides:
                    sides[i] = len(points)
                    points.append(points[i])
                    uv.append(side_uv)
                    light.append(light[i])
            triangles[j] = tuple(sides[i] for i in tri)

    def mapping(self, node, material, points, uv):
        """Return a texture index and UVs only for surfaces being re-dressed."""
        if node == "Parquet_chene_photo":
            return self.first_image + 1, [(y/13.4, (x+3.6)/7.2) for x,y,z in points]
        if material == "Office_warm_white_laminate" and node.startswith(("Bureau", "Retour", "Table_")):
            return self.first_image + 2, [(y/13.4, ((x+3.6)/7.2*403+.5)/848) for x,y,z in points]
        if node.startswith("Rayonnage_stockage") and material in RACK_SIDES:
            # Register the three photographed bays to the mesh shelf heights.
            levels = ((.12, .70, .97, .66), (.70, 1.30, .60, .32), (1.30, 1.94, .26, .07))
            coords = []
            for x,y,z in points:
                if z >= 1.94:
                    u = max(0, min(1, (13.06-y)/.92 if y > 12.08 else (12.07-y)/.90))
                    v = max(0, min(1, (2.63-z)/.66))
                    coords.append(((444.5+299*u)/750, (408.5+179*v)/848))
                    continue
                u = max(.035, min(.96, .5+(12.08-y)/2))
                lo, hi, bottom, top = next((band for band in levels if z < band[1]), levels[-1])
                v = bottom+(top-bottom)*max(0, min(1, (z-lo)/(hi-lo)))
                coords.append(((.5+439*u)/750, (408.5+439*v)/848))
            return self.first_image + 2, coords
        if node in self.walls:
            name = node
            coords = [(y/13.4, 1-z/2.7) for x,y,z in points]
        elif node == "Cloison_pleine_gauche":
            coords = []
            for x,y,z in points:
                if x > -.44:
                    side,u = "end",(y-6.075)/1.25
                elif y < 6.7:
                    side,u = "front",(x+3.6)/3.18
                else:
                    side,u = "rear",(-.42-x)/3.18
                coords.append(self.atlas_uv(side,u,1-z/2.7))
            return self.first_image, coords
        elif material == "Rideaux lin ivoire":
            front = node.startswith("COUPE_FACADE_AVANT")
            name = "windows_meeting" if front else "windows_workshop"
            lo, hi = min(p[0] for p in points), max(p[0] for p in points)
            zlo, zhi = min(p[2] for p in points), max(p[2] for p in points)
            coords = [((x-lo)/(hi-lo),(zhi-z)/(zhi-zlo)) for x,y,z in points]
        elif material == "Office_dark_lcd":
            name = "terminal" if node.startswith(("Portable", "Ecran_arriere_2", "Ecran_fenetre_B")) else "monitor"
            coords = uv
        elif node == "Tableau_blanc_surface" or material == "Prop_tan_pegboard" or node.startswith("PLAFOND_Dalle"):
            name = "whiteboard" if node == "Tableau_blanc_surface" else "workbench"
            if node.startswith("PLAFOND_Dalle"):
                name = "ceiling"
                pairs = [(x,y) for x,y,z in points]
            else:
                pairs = [(y if name == "workbench" else -y, -z) for x,y,z in points]
            u, v = zip(*pairs)
            u0, v0 = min(u), min(v)
            du, dv = max(u)-u0, max(v)-v0
            coords = [((a-u0)/du, (b-v0)/dv) for a,b in pairs]
        else:
            return None
        return self.first_image, [self.atlas_uv(name, u, v) for u, v in coords]
