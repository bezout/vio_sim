"""Offline diffuse lighting from the Blender office's ceiling panels and glazed ends."""
from math import sqrt


class OfficeLighting:
    def __init__(self, panels):
        if not panels:
            raise ValueError("Office export contains no ceiling panels")
        self.panels = [[p for p in panels if (p[1] < 6.7) == front] for front in (True, False)]

    def gain(self, point, normal):
        x, y, z = point
        nx, ny, nz = normal
        # A soft ambient term represents interreflection from the floor and walls.
        ambient = .46 + .12*max(0., min(1., z/2.7)) + .07*max(-nz, 0.)
        direct = 0.
        for px, py, pz in self.panels[int(y >= 6.7)]:
            dx, dy, dz = px-x, py-y, pz-z
            r2 = dx*dx + dy*dy + dz*dz + .32
            direct += max(0., nx*dx + ny*dy + nz*dz)*max(dz, 0.)/(r2*r2)
        # Each facade acts as a broad area source. Use the nearest opening
        # and a finite source radius so a point on the frame stays well lit.
        dy = -y if y < 6.7 else 13.4-y
        dx, dz = -.15*x, 1.45-z
        r2 = dx*dx + dy*dy + dz*dz + 2.5
        daylight = (.12 + .30*max(0., (nx*dx + ny*dy + nz*dz)/sqrt(r2)))/(1.+.055*r2)
        return min(1.13, ambient + .64*direct/(.58+direct) + daylight)


def triangle_normal(a, b, c):
    x,y,z = (b[i]-a[i] for i in range(3))
    u,v,w = (c[i]-a[i] for i in range(3))
    return (y*w-z*v, z*u-x*w, x*v-y*u)


def vertex_normals(points, triangles):
    # The GLB splits hard edges. Area weighting smooths the curved furniture
    # while keeping opposing faces of the same thin object independent.
    normals = [[0., 0., 0.] for _ in points]
    for a,b,c in triangles:
        nx,ny,nz = triangle_normal(points[a], points[b], points[c])
        for i in (a,b,c):
            n = normals[i]
            n[0] += nx
            n[1] += ny
            n[2] += nz
    for nx,ny,nz in normals:
        length = sqrt(nx*nx+ny*ny+nz*nz)
        yield (nx/length,ny/length,nz/length) if length else (0.,0.,1.)
