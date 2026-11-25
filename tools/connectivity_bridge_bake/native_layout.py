"""native proxy layout and shared authoring dimensions for the Connectivity bridge"""

from bisect import bisect_right
from collections import defaultdict, namedtuple
from itertools import product
import math
from pathlib import Path
import struct

PIER_CENTER = 5.35
PIER_CENTERS = (-PIER_CENTER, PIER_CENTER)
PIER_HALF_WIDTH = 0.80
PIER_DEPTH = 3.18
PIER_HALF_DEPTH = PIER_DEPTH * 0.5
PIER_LOW = 0.5
PIER_HIGH = 3.75
PIER_COURSES = ((PIER_LOW, 1.323, 1.80, 2.395, 3.08, PIER_HIGH),
                (PIER_LOW, 1.325, 1.80, 2.398, 3.08, PIER_HIGH))
SPAN_END = 6.2
DECK_BOTTOM = 5.60
DECK_TOP = 5.87
DECK_HALF_DEPTH = 1.10
PARAPET_TOP = 6.22
ARCH_X = (-6.2, -5.35, -4.55, -3.4, -2.25, -1.12, 0, 1.12, 2.25, 3.4, 4.55, 5.35, 6.2)
ARCH_BOTTOM = (3.75, 3.75, 3.75, 4.31, 4.70, 4.91, 4.976, 4.91, 4.70, 4.31, 3.75, 3.75, 3.75)
BED, NEAR_BANK, FAR_BANK, WATER = range(4)
MAX_MASONRY_CELLS = 320
STONE_DENSITY = 220.

EPSILON = 1e-7
BOX_FACES = ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3))
BANK_BOTTOM = -1.2
BANK_LANDING_HEIGHT = 0.
BED_X = (-24., -22., -20., -19.6, -18., -16.5, -15.9, -15.5, -15.1, -14.3, -13.2, -11., -8.5,
         -6.3, -3.4, -1.2, 1., 4.2, 6.4, 8.5, 11.6, 13.2, 14.3, 15.1, 15.5, 15.9, 16.5, 18.2, 19.6, 20., 22., 24.)
BED_Z = (-8., -7.2, -6.2, -5.25, -4.3, -2.6, -1.2, .4, 2.2, 3.9, 5.25, 6.2, 7.15, 8.)
HEADLAND_START = 13.2
BANK_X = (-26., -17.7, -8.8, 0., 8.8, 17.7, 26.)
NEAR_BANK_PROFILE = ((-36.5, .82), (-30.9, 1.02), (-23.3, 1.04), (-20.2, 1.18),
                     (-15.7, 1.23), (-12., 2.20), (-10.52, 1.64), (-8.51, .82),
                     (-7.77, .38), (-6.28, -.05))
FAR_BANK_PROFILE = ((7.98, -.47), (8.94, .39), (9.76, 1.29), (10.66, 2.02),
                    (11.83, 3.04), (13., 3.87))
# gravel bar on the near side of the right-hand channel, tapered at both ends
NEAR_BANK_GRAVEL = tuple((x+taper*(height+.12), height, z)
                         for x, taper in ((12.4, -.65), (8.5, .65))
                         for z, height in ((-2.32, -.12), (-4.72, -.12), (-2.64, .82), (-3.02, .69)))


Proxy = namedtuple('Proxy', ('center', 'points', 'mass'))
Masonry_Stone = namedtuple('Masonry_Stone', ('proxy', 'faces', 'role', 'bounds', 'zone'))
Masonry_Bond = namedtuple('Masonry_Bond', ('a', 'b', 'center', 'normal', 'area', 'strength', 'ring'))


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def norm(vector):
    inverse = 1/math.sqrt(dot(vector, vector))
    return tuple(value*inverse for value in vector)


def offset(a, b):
    return tuple(left-right for left, right in zip(a, b))


def clip_polygon(polygon, normal, plane):
    points = []
    crossings = []
    previous = polygon[-1]
    last_distance = dot(normal, previous[:3])-plane
    for current in polygon:
        distance = dot(normal, current[:3])-plane
        if (last_distance < -EPSILON) != (distance < -EPSILON):
            alpha = last_distance/(last_distance-distance)
            mixed = tuple(a+(b-a)*alpha for a, b in zip(previous, current))
            point = (*mixed[:3], *norm(mixed[3:6]), *mixed[6:]) if len(mixed) == 8 else mixed
            points.append(point)
            crossings.append(point[:3])
        if distance >= -EPSILON:
            points.append(current)
        previous, last_distance = current, distance
    return points, crossings


def face_axes(normal):
    reference = (1., 0., 0.) if abs(normal[0]) < .9 else (0., 1., 0.)
    u_axis = norm(cross(reference, normal))
    return u_axis, cross(normal, u_axis)


def ordered_face(points, normal):
    u_axis, v_axis = face_axes(normal)
    center = tuple(sum(point[axis] for point in points)/len(points) for axis in range(3))
    return sorted(points, key=lambda p: math.atan2(dot(offset(p, center), v_axis), dot(offset(p, center), u_axis)))


def solid_box(low, high):
    corners = tuple(product((low[0], high[0]), (low[1], high[1]), (low[2], high[2])))
    return tuple(tuple(corners[index] for index in face) for face in BOX_FACES)


def polygon_cross(polygon):
    a = polygon[0][:3]
    vectors = [offset(vertex[:3], a) for vertex in polygon[1:]]
    total = (0., 0., 0.)
    for p, q in zip(vectors, vectors[1:]):
        total = tuple(x+y for x, y in zip(total, cross(p, q)))
    return total


def clip_solid(faces, normal, plane):
    kept = []
    intersections = {}
    for polygon in faces:
        output, crossings = clip_polygon(polygon, normal, plane)
        area = polygon_cross(output) if len(output) >= 3 else (0., 0., 0.)
        if dot(area, area) > EPSILON**2:
            kept.append(output)
        for point in crossings:
            intersections.setdefault(tuple(round(value, 7) for value in point), point)
    cap = []
    if len(intersections) >= 3:
        cap = ordered_face(tuple(intersections.values()), tuple(-value for value in normal))
        kept.append(cap)
    return kept, cap


def solid_volume(faces):
    origin = faces[0][0]
    return sum(dot(offset(face[0], origin), cross(offset(face[j], origin), offset(face[j+1], origin)))
               for face in faces for j in range(1, len(face)-1))/6


def solid_points(faces):
    vertices = {tuple(round(value, 7) for value in point): point for face in faces for point in face}
    return tuple(vertices.values())


def outward_face_plane(face):
    normal = norm(polygon_cross(face))
    return normal, dot(normal, face[0])


def bevel_stone(faces, width, serial, *, mating_x: float | None = None, mating_fixed_axis: int | None = None):
    edges = defaultdict(list)
    for face in faces:
        normal, _ = outward_face_plane(face)
        for a, b in zip(face, face[1:]+face[:1]):
            edges[tuple(sorted((a, b)))].append(normal)
    for ordinal, ((a, b), normals) in enumerate(edges.items()):
        if len(normals) != 2:
            raise ValueError('authored stone edge does not have two incident faces')
        if a[0] == b[0] == mating_x and (mating_fixed_axis is None or a[mating_fixed_axis] == b[mating_fixed_axis]):
            continue
        if dot(*normals) > 1.-EPSILON:
            continue
        normal = norm(tuple(-x-y for x, y in zip(*normals)))
        distance = width*(1.+.21*math.sin(serial*1.79+ordinal*2.30))
        faces, _ = clip_solid(faces, normal, dot(normal, a)+distance)
    return tuple(faces)


def masonry_stone(role, faces, width, serial, zone='Center', *, mating_x: float | None = None):
    if width > 0.:
    # the deck's vertical corners close the cross-joint where the three rows meet
        fixed_axis = 2 if role == 'Deck' else None
        faces = bevel_stone(faces, width, serial, mating_x=mating_x, mating_fixed_axis=fixed_axis)
    points = solid_points(faces)
    volume = solid_volume(faces)
    if volume <= .002 or len(points) < 4:
        raise ValueError(f'empty intact {role} stone {serial}')
    center = tuple(sum(point[axis] for point in points)/len(points) for axis in range(3))
    local = tuple(offset(point, center) for point in points)
    low = tuple(min(point[axis] for point in points) for axis in range(3))
    high = tuple(max(point[axis] for point in points) for axis in range(3))
    return Masonry_Stone(Proxy(center, local, STONE_DENSITY*volume), faces, role, (low, high), zone)


def prism(x, bottom, top, depth):
    points = tuple(
        (side_x, side_y, side_z)
        for side_x, lower, upper, sides in zip(x, bottom, top, depth)
        for side_y in (lower, upper)
        for side_z in sides
    )
    center = tuple(sum(point[a] for point in points) / len(points) for a in range(3))
    local = tuple(tuple(point[a] - center[a] for a in range(3)) for point in points)
    # height and width interpolate linearly along X, so Simpson's rule is exact
    h0, h1 = (upper - lower for upper, lower in zip(top, bottom))
    w0, w1 = (positive - negative for negative, positive in depth)
    volume = (x[1] - x[0]) * (h0*w0 + (h0+h1)*(w0+w1) + h1*w1) / 6
    return Proxy(center, local, 200 * volume)


def box(x, y, z):
    return prism(x, (y[0], y[0]), (y[1], y[1]), (z, z))


def arch_stone_faces(section, z0, z1):
    x0, x1 = ARCH_X[section:section+2]
    y0, y1 = ARCH_BOTTOM[section:section+2]

    def extrados_x(x):
        return x+.95*(x/SPAN_END)*(1.-abs(x)/SPAN_END)

    corners = ((x0, y0), (extrados_x(x0), DECK_BOTTOM),
               (x1, y1), (extrados_x(x1), DECK_BOTTOM))
    points = tuple((x, y, z) for x, y in corners for z in (z0, z1))
    return tuple(tuple(points[index] for index in face) for face in BOX_FACES)


def staggered_courses(start, stop, target_width, phase):
    cuts = [start]
    position = start+target_width+phase
    while position < stop-.45*target_width:
        cuts.append(position)
        position += target_width*(1.+.10*math.sin(len(cuts)*1.73+phase*3.))
    return (*cuts, stop)


def span_mating_plane(x0: float, x1: float) -> float | None:
    if x0 == -SPAN_END:
        return x0
    if x1 == SPAN_END:
        return x1
    return None


def authored_masonry():
    stones = []
    targets = []

    def add(role, faces, bevel, *, mating_x: float | None = None):
        index = len(stones)
        stones.append(masonry_stone(role, faces, bevel, index, mating_x=mating_x))
        return index

    for center in PIER_CENTERS:
        add('Fixed', solid_box((center-.93, -.5, -1.71), (center+.93, 0., 1.71)), 0.)

    for pier, center in enumerate(PIER_CENTERS):
        role = 'Left_Pier' if pier == 0 else 'Right_Pier'
        courses = PIER_COURSES[pier]
        for course, (lower, upper) in enumerate(zip(courses, courses[1:])):
            seam_z = .085 if course%2 == 0 else -.11
            for row, (z0, z1) in enumerate(((-PIER_HALF_DEPTH, seam_z), (seam_z, PIER_HALF_DEPTH))):
                seam_x = center+(.075 if (course+row)%2 == 0 else -.092)
                for side, (x0, x1) in enumerate(((center-PIER_HALF_WIDTH, seam_x), (seam_x, center+PIER_HALF_WIDTH))):
                    index = add(role, solid_box((x0, lower, z0), (x1, upper, z1)), .042+.006*side)
                    if course == 0:
                        # the near stones precede the interior stones in the shot order
                        targets.append((index, ((x0+x1)*.5, (lower+upper)*.5, z0 if row == 0 else z1)))

    payload_first = len(stones)
    for row, (z0, z1) in enumerate(((-DECK_HALF_DEPTH, -.38), (-.38, .37), (.37, DECK_HALF_DEPTH))):
        cuts = staggered_courses(-SPAN_END, SPAN_END, 1.12, (0., -.31, .24)[row])
        for x0, x1 in zip(cuts, cuts[1:]):
            add('Deck', solid_box((x0, DECK_BOTTOM, z0), (x1, DECK_TOP, z1)), .028,
                mating_x=span_mating_plane(x0, x1))

    arch_first = len(stones)
    for section in range(len(ARCH_X)-1):
        seam = .065 if section%2 == 0 else -.06
        mating_x = span_mating_plane(ARCH_X[section], ARCH_X[section+1])
        for z0, z1 in ((-1.21, seam), (seam, 1.21)):
            add('Arch', arch_stone_faces(section, z0, z1), .032, mating_x=mating_x)
    arch_count = len(stones)-arch_first

    for row, (z0, z1) in enumerate(((-1.10, -.84), (.84, 1.10))):
        cuts = staggered_courses(-SPAN_END, SPAN_END, .94, (-.19, .16)[row])
        for index, (x0, x1) in enumerate(zip(cuts, cuts[1:])):
            mating_x = span_mating_plane(x0, x1)
            top = PARAPET_TOP if mating_x is not None else PARAPET_TOP+.028*math.sin(index*1.17+row)
            add('Parapet', solid_box((x0, DECK_TOP, z0), (x1, top, z1)), .031, mating_x=mating_x)

    for serial, center in enumerate(PIER_CENTERS):
        # keep the original visible mass and faces and put the world anchor below it
        faces = solid_box((center-.93, 0., -1.71), (center+.93, PIER_LOW, 1.71))
        stones.append(masonry_stone('Plinth', faces, .065, serial))
    return stones, payload_first, arch_count, tuple(targets)


def planar_hull(points):
    points = sorted(set(points))
    if len(points) < 3:
        return points

    def turn(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])

    chains = []
    for ordered in (points, reversed(points)):
        chain = []
        for p in ordered:
            while len(chain) >= 2 and turn(*chain[-2:], p) <= EPSILON:
                chain.pop()
            chain.append(p)
        chains.extend(chain[:-1])
    return chains


def intersect_planar_polygons(a, b):
    result = a
    for start, end in zip(b, b[1:]+b[:1]):
        edge = offset(end, start)
        inward = (-edge[1], edge[0])
        if not result:
            break
        result, _ = clip_polygon(result, inward, dot(inward, start))
    return result


def projected_interface(face_a, face_b, normal, distance):
    axis_u, axis_v = face_axes(normal)
    project_a = planar_hull((dot(axis_u, point), dot(axis_v, point)) for point in face_a)
    project_b = planar_hull((dot(axis_u, point), dot(axis_v, point)) for point in face_b)
    overlap = intersect_planar_polygons(project_a, project_b)
    if len(overlap) < 3:
        return ()
    ring = tuple(tuple(u*x+v*y+n*distance for u, v, n in zip(axis_u, axis_v, normal))
                 for x, y in overlap)
    return tuple(ordered_face(ring, normal))


def serialized_f32(value):
    return struct.unpack('<f', struct.pack('<f', float(number(value))))[0]


def measure_native_interface(ring, normal):
    # the cut owner measures the same Float32 corners against the stored area
    ring = tuple(tuple(map(serialized_f32, point)) for point in ring)
    measured_normal = norm(tuple(map(serialized_f32, normal)))
    origin = ring[0]
    area_vector = polygon_cross(ring)
    if dot(measured_normal, area_vector) < .018:
        return 0., origin, ring, normal

    # a narrow ring far from the asset origin can remain planar after packing
    # while rounding changes its slope. measure that packed plane in this case
    extent = max(max(axis)-min(axis) for axis in zip(*ring))
    tolerance = 8*2**-23*extent
    if any(abs(dot(measured_normal, offset(point, origin))) > tolerance for point in ring[1:]):
        normal = norm(area_vector)
        measured_normal = norm(tuple(map(serialized_f32, normal)))
        if any(abs(dot(measured_normal, offset(point, origin))) > tolerance for point in ring[1:]):
            raise ValueError(f'packed mortar ring is nonplanar at {origin}')

    moment = [0., 0., 0.]
    twice_area = 0.
    for point, next_point in zip(ring[1:-1], ring[2:]):
        a, b = offset(point, origin), offset(next_point, origin)
        weight = dot(measured_normal, cross(a, b))
        twice_area += weight
        for axis in range(3):
            moment[axis] += (a[axis]+b[axis])*weight
    center = tuple(p+m/(3.*twice_area) for p, m in zip(origin, moment))
    return twice_area*.5, center, ring, normal


def masonry_bonds(stones):
    bonds = []
    planes = [tuple(outward_face_plane(face) for face in stone.faces) for stone in stones]
    for a, first in enumerate(stones):
        for b in range(a+1, len(stones)):
            second = stones[b]
            if first.zone != second.zone and first.role != 'Fixed' and second.role != 'Fixed':
                continue
            if any(x > other_high+EPSILON or y > high+EPSILON for x, high, y, other_high in
                   zip(first.bounds[0], first.bounds[1], second.bounds[0], second.bounds[1])):
                continue
            for face_a, (normal, distance) in zip(first.faces, planes[a]):
                for face_b, (other_normal, other_distance) in zip(second.faces, planes[b]):
                    if dot(normal, other_normal) > -1.+EPSILON or abs(distance+other_distance) > EPSILON:
                        continue
                    ring = projected_interface(face_a, face_b, normal, distance)
                    if not ring:
                        continue
                    area, center, ring, bond_normal = measure_native_interface(ring, normal)
                    if area == 0.:
                        continue
                    if 'Fixed' in (first.role, second.role):
                        gain = 13.
                    elif 'Plinth' in (first.role, second.role) or 'Outer_Pier' in (first.role, second.role):
                        gain = 13.
                    else:
                        gain = 13. if first.zone == 'Center' and first.role in ('Left_Pier', 'Right_Pier') else 17.
                    strength = gain*(.55+min(1.6, area*1.5))
                    bonds.append(Masonry_Bond(a, b, center, bond_normal, area, strength, ring))
    validate_supports(stones, bonds)
    return tuple(bonds)


def validate_supports(stones, bonds):
    neighbors = [set() for _ in stones]
    for bond in bonds:
        neighbors[bond.a].add(bond.b)
        neighbors[bond.b].add(bond.a)

    def reachable(start, blocked):
        visited = {start}
        pending = [start]
        while pending:
            vertex = pending.pop()
            for adjacent in neighbors[vertex]-visited-blocked:
                visited.add(adjacent)
                pending.append(adjacent)
        return visited

    foundation = {i for i, stone in enumerate(stones) if stone.role == 'Fixed'}
    if len(reachable(0, set())) != len(stones) or not foundation <= reachable(0, set(range(len(stones)))-foundation):
        raise ValueError('intact bridge has disconnected masonry')
    payload = {i for i, stone in enumerate(stones) if stone.zone == 'Center' and stone.role in ('Arch', 'Deck', 'Parapet')}
    piers = []
    for i, role in enumerate(('Left_Pier', 'Right_Pier')):
        pier = {j for j, stone in enumerate(stones) if stone.role == role}
        piers.append(pier)
        if not payload <= reachable(i, pier):
            raise ValueError(f'bridge bearing {i} does not provide a separate support path')
    if payload & reachable(0, piers[0] | piers[1]):
        raise ValueError('bridge center is still supported after losing both inner piers')


def bed_surface(x, z):
    ledges = (0., HEADLAND_START, 14.32, 15.1, 15.45, 15.83, 16.43, 19.8, 21.6, 24.)
    heights = (0., 0., .23, .47, .57, 1.52, 2.83, 2.83, 3.32, 3.02)
    taper = max(0., min(1., (abs(z)-2.35)/2.8))
    profile_x = max(0., min(24., abs(x)+.31*math.sin(.61*z)*taper))
    index = max(0, min(len(ledges)-2, bisect_right(ledges, profile_x)-1))
    t = (profile_x-ledges[index])/(ledges[index+1]-ledges[index])
    headland = heights[index]+t*(heights[index+1]-heights[index])
    shoulder = max(0., min(1., (abs(z)-2.5)/4.1))
    water_side = max(0., min(1., (z-5.25)/2.75))
    gravel = math.sin(.82*x+.31*z)*math.sin(.48*x-.97*z)
    height = headland*(1.-.22*shoulder)+.12*shoulder*gravel
    height -= water_side*(.33+.11*gravel)
    if abs(x) < 8.5 and abs(z) < 5.1 or abs(x) == HEADLAND_START:
        height = BANK_LANDING_HEIGHT
    return tuple(map(serialized_f32, (x, height, z)))


def terrain_top_triangles(grid):
    for row, (near, far) in enumerate(zip(grid, grid[1:])):
        for column in range(len(near)-1):
            a, b = near[column:column+2]
            c, d = far[column:column+2]
            if (row+column)%2:
                yield (a, c, d)
                yield (a, d, b)
            else:
                yield (a, c, b)
                yield (b, c, d)


def bank_surface(x, z, height, piece):
    scale = min(1., abs(height)*.70)
    joint = math.sin(.46*x+.56*z)
    cleft = .64*math.sin(.31*x+.29*z)+.19*math.sin(1.52*x-1.62*z)
    edge = .34*joint+.14*math.sin(1.19*x+.81*z)
    top = height+scale*cleft
    if piece == NEAR_BANK:
        top = min(top, 1.97 if z < -12. else 2.28)
    return tuple(map(serialized_f32, (x, top, z+edge)))


def authored_banks():
    return tuple(
        (piece, tuple(tuple(bank_surface(x, z, height, piece) for x in BANK_X) for z, height in profile))
        for piece, profile in ((NEAR_BANK, NEAR_BANK_PROFILE), (FAR_BANK, FAR_BANK_PROFILE))
    )


def authored_bed():
    return tuple(tuple(bed_surface(x, z) for x in BED_X) for z in BED_Z)


def terrain_proxy(top):
    base = tuple((x, BANK_BOTTOM, z) for x, _, z in top)
    x, y, z = (sum(point[axis] for point in top)/3. for axis in range(3))
    thickness = y-BANK_BOTTOM
    center = tuple(map(serialized_f32, (x, BANK_BOTTOM+thickness*.5, z)))
    # the fixed eight-point cloud includes two distinct points strictly inside the prism
    interior = ((x, BANK_BOTTOM+thickness/3., z), (x, BANK_BOTTOM+2.*thickness/3., z))
    return Proxy(center, tuple(offset(point, center) for point in (*top, *base, *interior)), 0.)


def bank_probe_points(banks):
    column = BANK_X.index(0.)
    for (_, grid), probe_depths in zip(banks, ((-20., -7.5), (12.,))):
        centerline = tuple(row[column] for row in grid)
        depths = tuple(point[2] for point in centerline)
        for depth in probe_depths:
            row = bisect_right(depths, depth)-1
            a, b = centerline[row:row+2]
            fraction = (depth-a[2])/(b[2]-a[2])
            yield (a[0], a[1]+fraction*(b[1]-a[1]), depth)


def headland_triangles(bed):
    start = serialized_f32(HEADLAND_START)
    return (top for top in terrain_top_triangles(bed)
            if min(p[0] for p in top) >= start or max(p[0] for p in top) <= -start)


def static_proxy_groups(bed, banks):
    floor = box((-HEADLAND_START, HEADLAND_START), (-1, BANK_LANDING_HEIGHT), (-8, 8))
    groups = [(BED, (floor, *(terrain_proxy(top) for top in headland_triangles(bed))))]
    for piece, grid in banks:
        children = tuple(terrain_proxy(top) for top in terrain_top_triangles(grid))
        if piece == NEAR_BANK:
            center = tuple(sum(axis)/len(NEAR_BANK_GRAVEL) for axis in zip(*NEAR_BANK_GRAVEL))
            children += (Proxy(center, tuple(offset(point, center) for point in NEAR_BANK_GRAVEL), 0.),)
        groups.append((piece, children))
    return tuple(groups)


def number(value):
    value = round(value, 8)
    return f"{value:.9g}" if value else "0"


def vector(values):
    return "{" + ", ".join(number(value) for value in values) + "}"


def vector_list(points):
    return "{" + ", ".join(map(vector, points)) + "}"


def array(name, type_name, rows, *, read_only=False):
    rows = list(rows)
    binding = f"@(rodata)\n{name} :=" if read_only else f"{name} ::"
    return f"{binding} [{len(rows)}]{type_name}{{\n" + "".join(f"\t{row},\n" for row in rows) + "};\n"


def rows(values, width=12):
    return [", ".join(map(str, values[i:i+width])) for i in range(0, len(values), width)]


def emit_native_layout(path: Path, stones, bonds, payload_first, arch_count, targets, outer_demo, bed, banks):
    hull_points, hull_ranges = [], []
    for stone in stones:
        hull_ranges.append((len(hull_points), len(stone.proxy.points)))
        hull_points.extend(stone.proxy.points)
    incident = [[] for _ in stones]
    interface_ranges, interface_points = [], []
    for index, bond in enumerate(bonds):
        incident[bond.a].append(index)
        incident[bond.b].append(index)
        interface_ranges.append((len(interface_points), len(bond.ring)))
        interface_points.extend(bond.ring)
    offsets = [0]
    incident_flat = []
    for local in incident:
        incident_flat.extend(local)
        offsets.append(len(incident_flat))

    statics, static_proxies = [], []
    for piece, children in static_proxy_groups(bed, banks):
        statics.append(f"{{piece={piece}, first={len(static_proxies)}, count={len(children)}}}")
        for proxy in children:
            static_proxies.append(f"{{position={vector(proxy.center)}, points={vector_list(proxy.points)}}}")

    text = """// generated by the Connectivity bridge bake from intact authored masonry
package destruction_assets

import destruction "entasis:destruction"
import physics "entasis:physics"

Bridge_Role :: enum u8
{
	Fixed, Left_Pier, Right_Pier, Deck, Arch, Parapet, Plinth, Outer_Pier, Tower_Shaft, Tower_Battlement,
}
Bridge_Zone :: enum u8
{
	Center, Left_Approach, Right_Approach, Left_Tower, Right_Tower,
}
Bridge_Proxy :: struct
{
	position: physics.Vector3,
	points: [8]physics.Vector3,
}
Bridge_Static :: struct
{
	piece: u32,
	first, count: int,
}
Bridge_Hull_Range :: struct
{
	first, count: int,
}
BRIDGE_MASONRY_FRICTION :: f32(0.8);
BRIDGE_BEARINGS :: [2]destruction.Chunk_ID{0, 1};
BRIDGE_BED :: 0;
"""
    text += f"BRIDGE_PAYLOAD_FIRST :: {payload_first};\n"
    text += f"BRIDGE_ARCH_COUNT :: {arch_count};\n"
    text += f"BRIDGE_CHUNK_COUNT :: {len(stones)};\n"
    text += f"BRIDGE_HULL_COUNT :: {len(hull_ranges)};\n"
    text += f"BRIDGE_BOND_COUNT :: {len(bonds)};\n"
    payload_count = sum(stone.zone == 'Center' and stone.role in ('Deck', 'Arch', 'Parapet') for stone in stones)
    text += f"BRIDGE_PAYLOAD_COUNT :: {payload_count};\n"
    text += f"BRIDGE_MAX_INCIDENT :: {max(map(len, incident))};\n"
    text += f"BRIDGE_TARGET_DEPTH :: f32({number(PIER_HALF_DEPTH)});\n"
    text += f"BRIDGE_DECK_PROBE :: physics.Vector3{{0.2, {number((DECK_BOTTOM+DECK_TOP)/2)}, 0}};\n"
    text += f"BRIDGE_DECK_HALF_DEPTH :: f32({number(DECK_HALF_DEPTH)});\n"
    text += array("BRIDGE_DEMO_TARGETS", "destruction.Chunk_ID", (str(index) for index, _ in targets))
    text += array("BRIDGE_DEMO_POINTS", "physics.Vector3", (vector(point) for _, point in targets))
    outer_targets, outer_section = outer_demo
    text += f"BRIDGE_OUTER_DEMO_SECTION :: destruction.Chunk_ID({outer_section});\n"
    text += array("BRIDGE_OUTER_DEMO_TARGETS", "destruction.Chunk_ID", (str(index) for index, _ in outer_targets))
    text += array("BRIDGE_OUTER_DEMO_POINTS", "physics.Vector3", (vector(point) for _, point in outer_targets))
    text += array("BRIDGE_HULL_RANGES", "Bridge_Hull_Range",
                  (f"{{first={first}, count={count}}}" for first, count in hull_ranges))
    text += array("BRIDGE_HULL_POINTS", "physics.Vector3", map(vector, hull_points))
    text += array("BRIDGE_CHUNKS", "destruction.Chunk", (
        f"{{local_pose={{position={vector(stone.proxy.center)}, orientation={{w=1}}}}, mass={number(stone.proxy.mass)}, "
        f"shape_slot={i}, parent=-1, support=.Support" + (", anchor=.World}" if stone.role == 'Fixed' else "}")
        for i, stone in enumerate(stones)))
    roles = [f".{stone.role}" for stone in stones]
    text += "BRIDGE_ROLES :: [BRIDGE_CHUNK_COUNT]Bridge_Role{\n" + "".join(f"\t{row},\n" for row in rows(roles, 8)) + "};\n"
    zones = [f".{stone.zone}" for stone in stones]
    text += "BRIDGE_ZONES :: [BRIDGE_CHUNK_COUNT]Bridge_Zone{\n" + "".join(f"\t{row},\n" for row in rows(zones, 8)) + "};\n"
    text += array("BRIDGE_BONDS", "destruction.Bond", (
        f"{{a={bond.a}, b={bond.b}, centroid={vector(bond.center)}, normal={vector(bond.normal)}, "
        f"area={number(bond.area)}, strength={number(bond.strength)}}}" for bond in bonds))
    for name, type_name, values in (("BRIDGE_INCIDENT_STARTS", "int", offsets),
                                   ("BRIDGE_INCIDENT_BONDS", "destruction.Bond_ID", incident_flat)):
        text += f"{name} :: [{len(values)}]{type_name}{{\n" + "".join(f"\t{row},\n" for row in rows(values)) + "};\n"
    text += array('BRIDGE_INTERFACE_RANGES', 'Bridge_Hull_Range',
                  (f"{{first={first}, count={count}}}" for first, count in interface_ranges))
    text += array('BRIDGE_INTERFACE_POINTS', 'physics.Vector3', map(vector, interface_points))
    text += array("BRIDGE_STATICS", "Bridge_Static", statics)
    text += array("BRIDGE_STATIC_PROXIES", "Bridge_Proxy", static_proxies)
    text += array("BRIDGE_BANK_PROBES", "physics.Vector3", map(vector, bank_probe_points(banks)))
    text += array("BRIDGE_HEADLAND_PROBES", "physics.Vector3",
                  (vector(bed[BED_Z.index(2.2)][BED_X.index(x)]) for x in (-19.6, 19.6)))
    path.write_text(text, encoding="utf-8")
