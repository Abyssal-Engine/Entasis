"""intact load-bearing cells for the approaches and watchtowers"""


from native_layout import (
    ARCH_BOTTOM, BOX_FACES, DECK_BOTTOM, DECK_TOP, MAX_MASONRY_CELLS, PARAPET_TOP, SPAN_END,
    masonry_stone, solid_box,
)


APPROACH_ARCH_BOTTOM_INSET = .35
APPROACH_ARCH_TOP_INSET = .08
APPROACH_PARAPET_INSET = .21
APPROACH_DECK_LAP = .015
APPROACH_DECK_UNDERCUT = .27
APPROACH_X = (SPAN_END+APPROACH_ARCH_BOTTOM_INSET, 7.15, 8.05, 9.10, 10.05, 11.30, 12.10, 13.35, 14.45, 15.55)
APPROACH_SOFFIT = (ARCH_BOTTOM[-1], 3.87, 3.98, 3.60, 2.50, 2.50, 3.08, 3.44, 3.25, 2.48)
APPROACH_GRADE = (DECK_TOP, 5.63, 5.33, 5.02, 4.74, 4.44, 4.25, 3.93, 3.64, 3.20)
ARCH_SEAM_SHIFT = (0., -.15, -.06, .11, .14, -.15, -.09, -.01, .09, 0.)
OUTER_PIER_SPAN = (APPROACH_X[4], APPROACH_X[5])
TOWER_CENTER = 17.46
TOWER_BASE = 2.83
TOWER_SHAFT_TOP = 11.06


def add_stone(stones, zone, role, faces, bevel, *, mating_x: float | None = None):
    index = len(stones)
    stones.append(masonry_stone(role, faces, bevel, index, zone, mating_x=mating_x))
    return index


def course(sign, columns, bottoms, tops, depth, *, top_columns=None):
    if top_columns is None:
        top_columns = columns
    points = tuple((sign*x, y, z)
                   for lower_x, upper_x, lo, hi in zip(columns, top_columns, bottoms, tops)
                   for x, y in ((lower_x, lo), (upper_x, hi))
                   for z in depth)
    # mirror only X and keep the outward face winding
    rings = BOX_FACES if sign > 0 else tuple(face[::-1] for face in BOX_FACES)
    return tuple(tuple(points[i] for i in face) for face in rings)


def course_height(x, columns, heights):
    fraction = (x-columns[0])/(columns[1]-columns[0])
    return heights[0]+fraction*(heights[1]-heights[0])


def portal_deck_endpoint(columns, heights):
    start, end = columns
    y0, y1 = heights
    face_start = TOWER_CENTER-shaft_width(y0)
    face_end = TOWER_CENTER-shaft_width(y1)
    fraction = (face_start-start)/((end-start)-(face_end-face_start))
    return start+fraction*(end-start), y0+fraction*(y1-y0)


def add_approach(stones, sign, zone):
    seams = (SPAN_END, *(x+d for x, d in zip(APPROACH_X[1:], ARCH_SEAM_SHIFT[1:])))
    deck_base = (DECK_BOTTOM, *(height-.24 for height in APPROACH_GRADE[1:]))
    add_stone(stones, zone, 'Fixed',
              course(sign, OUTER_PIER_SPAN, (-.5, -.5), (0., 0.), (-1.50, 1.50)), 0.)
    targets = []
    for course_index, (bottom, top) in enumerate(zip((0., .81, 1.61), (.81, 1.61, 2.50))):
        x0, x1 = OUTER_PIER_SPAN
        if course_index > 0:
            intervals = ((x0, x1),)
        else:
            middle = (x0+x1)*.5
            intervals = ((x0, middle), (middle, x1))
        for near, far in ((-1.44, .045), (.045, 1.44)):
            for columns in intervals:
                faces = course(sign, columns, (bottom, bottom), (top, top), (near, far))
                cell = add_stone(stones, zone, 'Outer_Pier', faces, .027)
                if course_index == 0:
                    point = (sign*sum(columns)*.5, (bottom+top)*.5, near if near < 0. else far)
                    targets.append((cell, point))

    for i in range(len(APPROACH_X)-1):
        columns = APPROACH_X[i:i+2]
        ends = seams[i:i+2]
        bottoms, grade = deck_base[i:i+2], APPROACH_GRADE[i:i+2]
        mating_x = sign*SPAN_END if i == 0 else None
        arch_columns, arch_heights = ends, bottoms
        if i == 0:
            # keep the arch under the same deck plane and clear of the center when either side falls
            arch_start = SPAN_END+APPROACH_ARCH_TOP_INSET
            arch_columns = (arch_start, ends[1])
            arch_heights = (course_height(arch_start, ends, bottoms), bottoms[1])
        faces = course(sign, columns, APPROACH_SOFFIT[i:i+2], arch_heights, (-1.20, 1.20), top_columns=arch_columns)
        arch = add_stone(stones, zone, 'Arch', faces, .027)
        if columns == OUTER_PIER_SPAN:
            section = arch
        if i == 0:
            # a slight overlap in plan covers the seam. the underside retreats so the center can fall away
            lower_x, upper_x = SPAN_END+APPROACH_DECK_UNDERCUT, SPAN_END-APPROACH_DECK_LAP
            lower_y = course_height(lower_x, ends, bottoms)
            upper_y = course_height(upper_x, ends, grade)
            faces = course(sign, (lower_x, ends[1]), (lower_y, bottoms[1]), (upper_y, grade[1]),
                           (-1.14, 1.14), top_columns=(upper_x, ends[1]))
        elif i == len(APPROACH_X)-2:
            lower_x, lower_y = portal_deck_endpoint(ends, bottoms)
            upper_x, upper_y = portal_deck_endpoint(ends, grade)
            faces = course(sign, (ends[0], lower_x), (bottoms[0], lower_y), (grade[0], upper_y),
                           (-1.14, 1.14), top_columns=(ends[0], upper_x))
        else:
            faces = course(sign, ends, bottoms, grade, (-1.14, 1.14))
        add_stone(stones, zone, 'Deck', faces, .018)
        tops = (PARAPET_TOP, grade[1]+.36) if i == 0 else tuple(y+.36 for y in grade)
        rail_ends = ends
        if i == 0:
            # recess the upper coping and the lower soffit while keeping the roadway fitted
            rail_start = SPAN_END+APPROACH_PARAPET_INSET
            tops = (course_height(rail_start, ends, tops), tops[1])
            rail_ends = (rail_start, ends[1])
        for depth in ((-1.14, -.86), (.86, 1.14)):
            faces = course(sign, ends, grade, tops, depth, top_columns=rail_ends)
            add_stone(stones, zone, 'Parapet', faces, .022, mating_x=mating_x)

    # a free masonry return completes the end arch at the slope. its root still
    # runs through the center approach pier, away from the tower foundation
    abutment = 15.31
    soffit = course_height(abutment, APPROACH_X[-2:], APPROACH_SOFFIT[-2:])
    faces = course(sign, (abutment, APPROACH_X[-1]), (.56, .84), (soffit, APPROACH_SOFFIT[-1]), (-1.19, 1.19))
    add_stone(stones, zone, 'Outer_Pier', faces, .021)
    return tuple(targets), section


def shaft_width(height):
    return 1.90-(height-TOWER_BASE)*.027


def tower_course(sign, heights, footprint, widths=None):
    (x0, x1), (z0, z1) = footprint
    bottom, top = heights
    low, high = widths if widths else (shaft_width(bottom), shaft_width(top))
    points = tuple((sign*(TOWER_CENTER+x*width), y, z*width)
                   for x in (x0, x1) for y, width in ((bottom, low), (top, high)) for z in (z0, z1))
    rings = BOX_FACES if sign > 0 else tuple(face[::-1] for face in BOX_FACES)
    return tuple(tuple(points[i] for i in face) for face in rings)


def tower_wall(stones, sign, zone, wall, heights, spans, role='Tower_Shaft', widths=None):
    # full-thickness corner stone ends belong to the long walls
    thickness = (-1., -.74) if wall%2 == 0 else (.74, 1.)
    for span in spans:
        footprint = (span, thickness) if wall < 2 else (thickness, span)
        cell = tower_course(sign, heights, footprint, widths)
        add_stone(stones, zone, role, cell, .023)


def tower_spans(wall):
    return (-1., 1.) if wall < 2 else (-.74, .74)


def add_tower(stones, sign, zone):
    pad_top = TOWER_BASE
    pad = course(sign, (16.50, 19.43), (-.50, -.50), (pad_top, pad_top), (-1.95, 1.95))
    add_stone(stones, zone, 'Fixed', pad, 0.)
    # short free returns bear the overhang beside the stair on the rising bed
    for depth in ((-1.86, -1.40), (1.40, 1.86)):
        faces = course(sign, (15.65, 16.50), (1.15, 2.68), (TOWER_BASE, TOWER_BASE), depth)
        add_stone(stones, zone, 'Plinth', faces, .025)

    # preserve the portal at the bridge end and the staggered narrow slits above it
    levels = (TOWER_BASE, 3.19, 4.37, 6.30, 8.40, 9.71, TOWER_SHAFT_TOP)
    openings = {(1, 2): (-.30, .30), (2, 0): (-.56, -.32), (2, 1): (.32, .56),
                (3, 3): (-.13, .13), (4, 1): (-.36, -.14), (4, 2): (-.11, .11)}
    for tier, heights in enumerate(zip(levels, levels[1:])):
        for wall in range(4):
            low, high = tower_spans(wall)
            opening = openings.get((tier, wall))
            spans = ((low, opening[0]), (opening[1], high)) if opening else ((low, high),)
            role = 'Plinth' if tier == 0 else 'Tower_Shaft'
            tower_wall(stones, sign, zone, wall, heights, spans, role)

    floor = tower_course(sign, (8.40, 8.54), ((-.74, .74), (-.74, .74)))
    add_stone(stones, zone, 'Tower_Shaft', floor, .016)

    # the projecting cornice and individual crenels leave air between merlons
    crown = (TOWER_SHAFT_TOP, 11.41)
    widths = (shaft_width(TOWER_SHAFT_TOP), 1.92)
    for wall in range(4):
        tower_wall(stones, sign, zone, wall, crown, (tower_spans(wall),), widths=widths)
        caps = ((-1., -.74), (-.14, .14), (.74, 1.)) if wall < 2 else (
            (-.57, -.25), (.25, .57))
        tower_wall(stones, sign, zone, wall, (11.41, 11.86), caps, 'Tower_Battlement', (1.92, 1.92))


def append_outer_masonry(stones):
    # the connected foundation is wholly below both the channel and headlands
    foundation = solid_box((-20.2, -1.05, -2.27), (20.2, -.50, 2.27))
    add_stone(stones, 'Center', 'Fixed', foundation, 0.)
    demo = add_approach(stones, -1, 'Left_Approach')
    add_approach(stones, 1, 'Right_Approach')
    add_tower(stones, -1, 'Left_Tower')
    add_tower(stones, 1, 'Right_Tower')
    if len(stones) > MAX_MASONRY_CELLS:
        raise ValueError(f'bridge has {len(stones)} intact cells, above the {MAX_MASONRY_CELLS} cell limit')
    return demo
