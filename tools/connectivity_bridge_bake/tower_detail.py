"""author dressed masonry relief on the moving watchtower members"""

from collections import namedtuple
import math

from native_layout import clip_polygon, dot, outward_face_plane, polygon_cross
from outer_masonry import TOWER_BASE, TOWER_CENTER, TOWER_SHAFT_TOP, shaft_width


STONE = 0
SHADE = 2
TRIM = 4
COURSE_HEIGHT = .28
BLOCK_WIDTH = .58
MORTAR_GAP = .035

Tower_Panel = namedtuple('Tower_Panel', ('origin', 'face', 'normal', 'axis', 'side',
                                        'minimum', 'maximum', 'span_center', 'span_radius'))


def face_center(face):
    return tuple(sum(p[axis] for p in face)/len(face) for axis in range(3))


def tower_radius(height):
    if height >= 11.41:
        return 1.92
    if height > TOWER_SHAFT_TOP:
        progress = (height-TOWER_SHAFT_TOP)/(11.41-TOWER_SHAFT_TOP)
        radius = shaft_width(TOWER_SHAFT_TOP)
        return radius+progress*(1.92-radius)
    return shaft_width(height)


def tower_panel(origin, face, tower_x):
    normal, _ = outward_face_plane(face)
    outward_axis = 0 if abs(normal[0]) > abs(normal[2]) else 2
    span_axis = 2-outward_axis
    if abs(normal[outward_axis]) < .76 or abs(normal[span_axis]) > .15:
        return None
    center = face_center(face)
    side = -1 if normal[outward_axis] < 0. else 1
    center_of_tower = (tower_x, 0., 0.)
    depth = side*(center[outward_axis]-center_of_tower[outward_axis])
    radius = tower_radius(center[1])
    if abs(radius-depth) > .08:
        return None
    minimum = min(p[span_axis] for p in face), min(p[1] for p in face)
    maximum = max(p[span_axis] for p in face), max(p[1] for p in face)
    if maximum[0]-minimum[0] < .10 or maximum[1]-minimum[1] < .14:
        return None
    # the long walls own the corners. the short walls end against their returns
    span_radius = radius if outward_axis == 2 else radius*.74
    return Tower_Panel(origin, face, normal, span_axis, side, minimum, maximum,
                       center_of_tower[span_axis], span_radius)


def emit_face(emit, origin, style, polygon):
    indices = tuple(index for i in range(1, len(polygon)-1) for index in (0, i, i+1))
    emit(origin, style, polygon, indices)


def emit_dressed_stone(emit, origin, style, polygon, normal, height, seed):
    area = polygon_cross(polygon)
    if dot(area, area) < .009**2:
        return
    center = face_center(polygon)
    bevel = .14+.045*math.sin(seed*1.27)
    base = tuple(tuple(vertex[axis]-normal[axis]*.003 for axis in range(3)) for vertex in polygon)
    crown = tuple(tuple(vertex[axis]+normal[axis]*height+(center[axis]-vertex[axis])*bevel
                        for axis in range(3)) for vertex in polygon)
    emit_face(emit, origin, style, crown)
    for i, j in zip(range(len(base)), (*range(1, len(base)), 0)):
        emit_face(emit, origin, style, (base[i], base[j], crown[j], crown[i]))


def clip_block(panel, left, right, bottom, top):
    if right <= left or top <= bottom:
        return ()
    polygon = panel.face
    axis = panel.axis
    rightward = (1., 0., 0.) if axis == 0 else (0., 0., 1.)
    bounds = ((rightward, left, panel.minimum[0]),
              (tuple(-n for n in rightward), -right, -panel.maximum[0]),
              ((0., 1., 0.), bottom, panel.minimum[1]),
              ((0., -1., 0.), -top, -panel.maximum[1]))
    for normal, bound, extent in bounds:
        if bound > extent:
            polygon, _ = clip_polygon(polygon, normal, bound)
            if len(polygon) < 3:
                return ()
    return polygon


def course_offset(row, column, side):
    return .025*math.sin(row*3.17+column*1.38+side*.49)


def dressed_wall(emit, panel):
    minimum, maximum = panel.minimum, panel.maximum
    y0, y1 = minimum[1], maximum[1]
    first_course = math.floor((y0-TOWER_BASE)/COURSE_HEIGHT)
    last_course = math.ceil((y1-TOWER_BASE)/COURSE_HEIGHT)
    full_left = panel.span_center-panel.span_radius
    full_right = panel.span_center+panel.span_radius
    # a jamb is a free edge inside the continuous wall's span
    left_jamb = minimum[0]-full_left > .12
    right_jamb = full_right-maximum[0] > .12

    for row in range(first_course, last_course):
        bottom = TOWER_BASE+row*COURSE_HEIGHT+MORTAR_GAP*.5
        top = bottom+COURSE_HEIGHT-MORTAR_GAP
        shift = panel.span_center+(row%2)*BLOCK_WIDTH*.5
        quoin_width = .26+(row%2)*.09
        middle = (minimum[0]+maximum[0])*.5
        left_end = min(middle-MORTAR_GAP*.5, minimum[0]+.18 if left_jamb else full_left+quoin_width)
        right_start = max(middle+MORTAR_GAP*.5, maximum[0]-.18 if right_jamb else full_right-quoin_width)
        for left, right in ((minimum[0], left_end), (right_start, maximum[0])):
            polygon = clip_block(panel, left, right, bottom, top)
            if len(polygon) >= 3:
                emit_dressed_stone(emit, panel.origin, SHADE, polygon, panel.normal, .064, row+panel.side)
        field_left = max(minimum[0], left_end+MORTAR_GAP)
        field_right = min(maximum[0], right_start-MORTAR_GAP)
        first_block = math.floor((field_left-shift)/BLOCK_WIDTH)
        last_block = math.ceil((field_right-shift)/BLOCK_WIDTH)
        for column in range(first_block, last_block):
            left = max(field_left, shift+column*BLOCK_WIDTH+course_offset(row, column, panel.side)+MORTAR_GAP*.5)
            right = min(field_right, shift+(column+1)*BLOCK_WIDTH+course_offset(row, column+1, panel.side)-MORTAR_GAP*.5)
            polygon = clip_block(panel, left, right, bottom, top)
            if len(polygon) < 3:
                continue
            seed = row*13+column*7+panel.side*11
            style = SHADE if seed%11 == 0 else STONE
            height = .046+.013*math.sin(seed*.59)
            emit_dressed_stone(emit, panel.origin, style, polygon, panel.normal, height, seed)


def dressed_cornice(emit, panel, role):
    bottom, top = panel.minimum[1], panel.maximum[1]
    middle = bottom+(top-bottom)*(.29 if role == 'Tower_Battlement' else .64)
    for low, high, style in ((bottom, middle, SHADE), (middle, top, TRIM)):
        polygon = clip_block(panel, panel.minimum[0], panel.maximum[0], low+.008, high-.008)
        if len(polygon) >= 3:
            emit_dressed_stone(emit, panel.origin, style, polygon, panel.normal, .04, panel.origin)


def append_tower_detail(stones, emit):
    for origin, stone in enumerate(stones):
        if stone.zone not in ('Left_Tower', 'Right_Tower') or stone.role == 'Fixed':
            continue
        tower_x = -TOWER_CENTER if stone.zone == 'Left_Tower' else TOWER_CENTER
        for face in stone.faces:
            panel = tower_panel(origin, face, tower_x)
            if panel is not None:
                if face_center(face)[1] >= TOWER_SHAFT_TOP:
                    dressed_cornice(emit, panel, stone.role)
                else:
                    dressed_wall(emit, panel)
            elif stone.role == 'Tower_Battlement' and all(point[1] > 11.84 for point in face):
                normal, _ = outward_face_plane(face)
                if normal[1] > .98:
                    emit_dressed_stone(emit, origin, TRIM, face, normal, .039, origin)
