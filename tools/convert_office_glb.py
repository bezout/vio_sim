#!/usr/bin/env python3
"""Convert the Blender office GLB into VioSim's indexed, Z-up mesh."""
import argparse
import io
import json
import math
from pathlib import Path
import struct
from PIL import Image
from office_lighting import OfficeLighting, vertex_normals
from office_photos import OfficePhotos, RACK_SIDES


def srgb(linear):
    return 255*(1.055*math.pow(linear,1/2.4)-.055 if linear > .00313 else 12.92*linear)


def convert(source, output):
    with source.open("rb") as stream:
        magic, version, _ = struct.unpack("<4sII", stream.read(12))
        if (magic, version) != (b"glTF", 2):
            raise ValueError("Expected a glTF 2.0 binary")
        size, kind = struct.unpack("<I4s", stream.read(8))
        if kind != b"JSON":
            raise ValueError("Missing GLB JSON chunk")
        doc = json.loads(stream.read(size))
        size, kind = struct.unpack("<I4s", stream.read(8))
        if kind != b"BIN\0":
            raise ValueError("Missing GLB binary chunk")
        binary = stream.read(size)

    def accessor(index):
        a = doc["accessors"][index]
        view = doc["bufferViews"][a["bufferView"]]
        fmt = "<" + {5123: "H", 5125: "I", 5126: "f"}[a["componentType"]] * {
            "SCALAR": 1, "VEC2": 2, "VEC3": 3
        }[a["type"]]
        start = view.get("byteOffset", 0) + a.get("byteOffset", 0)
        stride = view.get("byteStride", struct.calcsize(fmt))
        return [struct.unpack_from(fmt, binary, start + i * stride) for i in range(a["count"])]

    def transform(node, p):
        # The Blender export uses node-local translation, rotation and scale.
        if "matrix" in node:
            raise ValueError("Expected Blender TRS nodes")
        px, py, pz = (a*b for a, b in zip(p, node.get("scale", (1, 1, 1))))
        x, y, z, w = node.get("rotation", (0, 0, 0, 1))
        u, v, s = 2*(y*pz-z*py), 2*(z*px-x*pz), 2*(x*py-y*px)
        a, b, c = node.get("translation", (0, 0, 0))
        return (a+px+w*u+y*s-z*v, b+py+w*v+z*u-x*s, c+pz+w*s+x*v-y*u)

    def hierarchy(index, parents):
        node = doc["nodes"][index]
        chain = (node,) + parents
        yield node, chain
        for child in node.get("children", ()):
            yield from hierarchy(child, chain)

    def world_point(p, chain):
        for step in chain:
            p = transform(step, p)
        return (p[0], -p[2], p[1])

    roots = doc["scenes"][doc.get("scene", 0)]["nodes"]
    nodes = [entry for root in roots for entry in hierarchy(root, ())]
    lighting = OfficeLighting([world_point((0,0,0), chain) for node, chain in nodes
                               if node.get("name", "").startswith("PLAFOND_LED")])
    vertices, triangles, light_values = bytearray(), bytearray(), bytearray()
    groups = []
    photos = OfficePhotos(Path(__file__).resolve().parents[1] / "assets/textures/xvisio_office",
                          len(doc["images"]), lighting)
    photo_materials = {}

    def photo_material(image):
        return photo_materials.setdefault(image, len(doc["materials"]) + len(photo_materials))

    def append_surface(points, uv, faces, light, material):
        base = len(vertices)//20
        group = len(groups)
        groups.append(material)
        for p, coords in zip(points, uv):
            vertices.extend(struct.pack("<5f", *p, *coords))
        light_values.extend(struct.pack(f"<{len(light)}f", *light))
        for a,b,c in faces:
            triangles.extend(struct.pack("<4I", base+a, base+b, base+c, group))

    for node, chain in nodes:
        if "mesh" in node:
            for primitive in doc["meshes"][node["mesh"]]["primitives"]:
                if primitive.get("mode", 4) != 4:
                    raise ValueError("Expected triangles")
                attributes = primitive["attributes"]
                points = accessor(attributes["POSITION"])
                uv = accessor(attributes["TEXCOORD_0"]) if "TEXCOORD_0" in attributes else [(0, 0)]*len(points)
                world = [world_point(p, chain) for p in points]
                indices = accessor(primitive["indices"]) if "indices" in primitive else [(i,) for i in range(len(points))]
                material = primitive["material"]
                name = node["name"]
                surface = doc["materials"][material]["name"]
                if surface == "Vitrage bleu du soir":
                    # Preserve existing surface IDs. Clear glazing admits rays
                    # to the exterior; frames, handles and curtains stay solid.
                    groups.append(material)
                    continue
                faces = [tuple(i[0] for i in indices[j:j+3]) for j in range(0,len(indices),3)]
                mapped = photos.mapping(name, surface, world, uv)
                if mapped is not None:
                    image, uv = mapped
                    material = photo_material(image)
                photos.add_shadows(name, world, faces)
                if name in photos.walls or name == "Cloison_pleine_gauche":
                    light = [1.]*len(world)  # high-resolution bake on these large faces
                else:
                    light = [lighting.gain(p,n) for p,n in zip(world, vertex_normals(world,faces))]
                if name.startswith("Rayonnage_stockage") and surface in RACK_SIDES:
                    photos.rack_side_uvs(surface, world, faces, uv, light)
                append_surface(world, uv, faces, light, material)

    # Looking obliquely through a pane sees the lateral scenery or the near
    # lawn. Fold the panorama around both ends rather than extending edge pixels.
    outside = photo_material(photos.first_image+3)
    for facade, direction, center in [(0., -1, .33), (13.4, 1, .67)]:
        def exterior_quad(coords, uv):
            points = [(direction*x,facade+direction*y,z) for x,y,z in coords]
            append_surface(points,uv,[(0,1,2),(0,2,3)],[1.]*4,outside)

        lo,hi = center-.23,center+.23
        outline = [(-13,0,0.),(-13,12,lo),(13,12,hi),(13,0,1.)]
        for (x0,y0,u0),(x1,y1,u1) in zip(outline,outline[1:]):
            exterior_quad([(x0,y0,-.08),(x1,y1,-.08),(x1,y1,11),(x0,y0,11)],
                          [(u0,.68),(u1,.68),(u1,.04),(u0,.04)])
        footprint = [(-13,0),(-13,12),(13,12),(13,0)]
        for z, edge, far in [(-.08,.995,.68),(11.,0.,.04)]:
            exterior_quad([(x,y,z) for x,y in footprint],[(0.,edge),(lo,far),(hi,far),(1.,edge)])

    output.mkdir(parents=True, exist_ok=True)
    for i, image in enumerate(doc["images"]):
        view = doc["bufferViews"][image["bufferView"]]
        start = view.get("byteOffset", 0)
        with Image.open(io.BytesIO(binary[start:start+view["byteLength"]])) as image:
            image.convert("L").save(output/f"image_{i}.png")
            image.convert("RGB").save(output/f"rgb_{i}.png")
    baked = photos.finish("L")
    for i, image in enumerate(baked, len(doc["images"])):
        image.save(output/f"image_{i}.png")
    for i, image in enumerate(photos.finish("RGB"), len(doc["images"])):
        image.save(output/f"rgb_{i}.png")

    palette = bytearray()
    with (output/"office.mesh").open("wb") as stream:
        stream.write(struct.pack("<8s5I", b"VIOMESH2", len(vertices)//20, len(triangles)//16,
                                 len(groups), len(doc["materials"]) + len(photo_materials),
                                 len(doc["images"]) + len(baked)))
        stream.write(vertices)
        stream.write(triangles)
        stream.write(struct.pack(f"<{len(groups)}I", *groups))
        for material in doc["materials"]:
            pbr = material.get("pbrMetallicRoughness", {})
            rgb = pbr.get("baseColorFactor", (1, 1, 1))
            linear = sum(x*w for x,w in zip(rgb, (.213,.715,.072)))
            gray = srgb(linear)
            palette.extend(round(srgb(channel)) for channel in rgb[:3])
            texture = pbr.get("baseColorTexture")
            image = doc["textures"][texture["index"]]["source"] if texture else -1
            strength = material.get("extensions", {}).get("KHR_materials_emissive_strength", {}).get("emissiveStrength", 1)
            emissive = max(material.get("emissiveFactor", (0, 0, 0))) * strength
            stream.write(struct.pack("<iff", image, gray, emissive))
        for image in photo_materials:
            stream.write(struct.pack("<iff", image, 255., 0.))
            palette.extend((255,255,255))
        stream.write(light_values)
    (output/"materials.rgb").write_bytes(palette)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("glb", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    convert(args.glb, args.output)
