"""author the bridge's slate courses, voussoirs and bronze fittings"""

import math
from bisect import bisect_right

from native_layout import ARCH_BOTTOM, ARCH_X, PIER_HIGH, clip_polygon, cross, dot, norm, offset, outward_face_plane, polygon_cross
from outer_masonry import APPROACH_SOFFIT, APPROACH_X


STONE, SHADE, TRIM = 0, 2, 4


def face_ring(emit, origin, style, points):
    indices = []
    for corner in range(1, len(points)-1):
        area = cross(offset(points[corner], points[0]), offset(points[corner+1], points[0]))
        if dot(area, area) > 1e-12:
            indices.extend((0, corner, corner+1))
    if indices:
        emit(origin, style, points, indices)


def translate(point, direction, distance):
    return tuple(value+axis*distance for value, axis in zip(point, direction))


def clip_to_face(polygon, face, normal):
    for first, second in zip(face, face[1:]+face[:1]):
        inward = cross(normal, offset(second, first))
        polygon, _ = clip_polygon(polygon, inward, dot(inward, first))
        if len(polygon) < 3:
            return ()
    return tuple(polygon)


def inset_panel(emit, origin, style, outline, normal, rise):
    if len(outline) < 3:
        return
    area = polygon_cross(outline)
    if dot(area, area) < 1e-12:
        return
    center = tuple(sum(point[axis] for point in outline)/len(outline) for axis in range(3))
    bed = tuple(translate(point, normal, -.003) for point in outline)
    top = tuple(translate(tuple(a+.10*(b-a) for a, b in zip(point, center)), normal, rise) for point in outline)
    face_ring(emit, origin, style, top)
    for index in range(len(bed)):
        next_index = (index+1)%len(bed)
        face_ring(emit, origin, style, (bed[index], bed[next_index], top[next_index], top[index]))


def face_basis(normal):
    if abs(normal[1]) > .64:
        u = norm((1.-normal[0]*normal[0], -normal[0]*normal[1], -normal[0]*normal[2]))
    else:
        u = norm(cross((0., 1., 0.), normal))
    return u, cross(normal, u)


def clipped_courses(emit, origin, face, normal, distance, tile_width, tile_height):
    u, v = face_basis(normal)
    w = tuple(axis*distance for axis in normal)
    columns, rows = tuple(dot(u, point) for point in face), tuple(dot(v, point) for point in face)
    gap = .018
    for row in range(math.floor(min(rows)/tile_height), math.ceil(max(rows)/tile_height)):
        shift = tile_width*.5*(row%2)
        y0, y1 = row*tile_height+gap, (row+1)*tile_height-gap
        for column in range(math.floor((min(columns)-shift)/tile_width), math.ceil((max(columns)-shift)/tile_width)):
            x0, x1 = column*tile_width+shift+gap, (column+1)*tile_width+shift-gap
            outline = tuple(tuple(a*x+b*y+c for a, b, c in zip(u, v, w))
                            for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)))
            panel = clip_to_face(outline, face, normal)
            style = SHADE if (3*column-2*row)%11 == 0 else STONE
            inset_panel(emit, origin, style, panel, normal, .031)


def arch_profile(zone):
    if zone == 'Center':
        return ARCH_X, ARCH_BOTTOM
    if zone == 'Right_Approach':
        return APPROACH_X, APPROACH_SOFFIT
    return tuple(-x for x in reversed(APPROACH_X)), APPROACH_SOFFIT[::-1]


def profile_point(columns, heights, x):
    interval = min(len(columns)-2, max(0, bisect_right(columns, x)-1))
    dx = columns[interval+1]-columns[interval]
    slope = (heights[interval+1]-heights[interval])/dx
    return heights[interval]+slope*(x-columns[interval]), slope


def arch_panels(emit, origin, zone, face, normal, distance):
    columns, heights = arch_profile(zone)
    first = max(columns[0], min(point[0] for point in face))
    last = min(columns[-1], max(point[0] for point in face))
    tile_width = .37 if zone == 'Center' else .31
    width = .28 if zone == 'Center' else .23
    midpoint = (first+last)*.5
    height, slope = profile_point(columns, heights, midpoint)
    spandrel, _ = clip_polygon(face, (-slope, 1., 0.), height-slope*midpoint+width+.017)
    if len(spandrel) >= 3:
        clipped_courses(emit, origin, tuple(spandrel), normal, distance, .62, .32)
    for column in range(math.floor(first/tile_width), math.ceil(last/tile_width)):
        x0, x1 = column*tile_width+.011, (column+1)*tile_width-.011
        y0, slope0 = profile_point(columns, heights, x0)
        y1, slope1 = profile_point(columns, heights, x1)
        xy = ((x0, y0+.012), (x1, y1+.012),
              (x1-width*slope1*.6, y1+width), (x0-width*slope0*.6, y0+width))
        if normal[2] < 0.:
            xy = xy[::-1]
        polygon = tuple((x, y, (distance-normal[0]*x-normal[1]*y)/normal[2]) for x, y in xy)
        style = TRIM if zone == 'Center' and column in (-1, 0) else STONE
        inset_panel(emit, origin, style, clip_to_face(polygon, face, normal), normal, .068)


def coping_band(emit, origin, face, normal):
    u, _ = face_basis(normal)
    coords = tuple((dot(u, point), point[1]) for point in face)
    middle = (min(x for x, _ in coords)+max(x for x, _ in coords))*.5
    left = max((point for point in coords if point[0] <= middle), key=lambda point: point[1])
    right = max((point for point in coords if point[0] > middle), key=lambda point: point[1])
    slope = (right[1]-left[1])/(right[0]-left[0])
    cross_section = max(y-slope*x for x, y in coords)-min(y-slope*x for x, y in coords)
    lower, _ = clip_polygon(face, translate((0., 1., 0.), u, -slope),
                            left[1]-slope*left[0]-min(.075, .22*cross_section))
    if len(lower) >= 3:
        inset_panel(emit, origin, TRIM, tuple(lower), normal, .037)


def decorative_face(emit, origin, stone, face, normal, distance, area):
    role = stone.role
    if role == 'Arch' and abs(normal[2]) > .94 and abs(face[0][2]) > .99:
        arch_panels(emit, origin, stone.zone, face, normal, distance)
    elif role in ('Left_Pier', 'Right_Pier', 'Outer_Pier', 'Plinth') and abs(normal[1]) < .24 and area > .13:
        clipped_courses(emit, origin, face, normal, distance, .52, .29)
        if role == 'Plinth' or role in ('Left_Pier', 'Right_Pier') and abs(stone.bounds[1][1]-PIER_HIGH) < .05:
            coping_band(emit, origin, face, normal)
    elif role == 'Parapet' and area > .12:
        if normal[1] > .70:
            inset_panel(emit, origin, STONE, face, normal, .042)
        elif abs(normal[2]) > .94 and abs(face[0][2]) > .99:
            clipped_courses(emit, origin, face, normal, distance, .45, .21)
            coping_band(emit, origin, face, normal)
    elif role == 'Deck' and normal[1] > .70 and area > .2:
        clipped_courses(emit, origin, face, normal, distance, .57, .44)


def append_masonry_art(stones, emit):
    for origin, stone in enumerate(stones):
        if stone.zone.endswith('_Tower') or stone.role == 'Fixed':
            continue
        for face in stone.faces:
            normal, distance = outward_face_plane(face)
            area_vector = polygon_cross(face)
            area = .5*math.sqrt(dot(area_vector, area_vector))
            decorative_face(emit, origin, stone, face, normal, distance, area)
