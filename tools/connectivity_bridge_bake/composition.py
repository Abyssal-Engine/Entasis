"""assemble the authored bridge masonry, details and gorge meshes"""

from array import array
from collections import namedtuple
import math
import struct
import sys

from native_layout import BANK_BOTTOM, BED, BOX_FACES, NEAR_BANK, NEAR_BANK_GRAVEL, WATER, authored_masonry, masonry_bonds, terrain_top_triangles
from outer_masonry import append_outer_masonry

VERTEX = struct.Struct('<3f')
MeshBatch = namedtuple('MeshBatch', ('vertices', 'indices'))


def append_indexed(batches, piece, style, vertices, indices):
    key = piece, style
    batch = batches.get(key)
    if batch is None:
        batch = MeshBatch(bytearray(), array('I'))
        batches[key] = batch
    first = len(batch.vertices)//VERTEX.size
    for point in vertices:
        batch.vertices.extend(VERTEX.pack(*point[:3]))
    batch.indices.extend(first+index for index in indices)


def mesh_index_bytes(batch):
    if sys.byteorder == 'little':
        return batch.indices.tobytes()
    copy = batch.indices[:]
    copy.byteswap()
    return copy.tobytes()


def compose_masonry():
    stones, payload_first, arch_count, targets = authored_masonry()
    outer_demo = append_outer_masonry(stones)
    bonds = masonry_bonds(stones)
    return stones, bonds, payload_first, arch_count, targets, outer_demo


def terrain_triangle(batches, piece, points):
    append_indexed(batches, piece, 0, points, (0, 1, 2))


def terrain_patch(batches, piece, grid, skirt_base: float | None = -1.2):
    for points in terrain_top_triangles(grid):
        terrain_triangle(batches, piece, points)
    if skirt_base is not None:
        outline = [*grid[0][::-1], *(row[0] for row in grid[1:]),
                   *grid[-1][1:], *(row[-1] for row in grid[-2:0:-1])]
        for a, b in zip(outline, outline[1:]+outline[:1]):
            c, d = (a[0], skirt_base, a[2]), (b[0], skirt_base, b[2])
            terrain_triangle(batches, piece, (a, b, d))
            terrain_triangle(batches, piece, (a, d, c))


def scree_rock(batches, piece, origin, radius_x, radius_z, height, yaw):
    x, y, z = origin
    base = []
    shoulders = []
    for index, breadth in enumerate((1., .73, 1.08, .87, .91, .67)):
        angle = yaw+math.tau*index/6
        dx = math.cos(angle)*radius_x*breadth
        dz = math.sin(angle)*radius_z*breadth
        base.append((x+dx, y-.06, z+dz))
        shoulders.append((x+dx*.67, y+height*(.51+.22*math.sin(index+2*yaw)), z+dz*.67))
    crown = (x+.17*radius_x, y+height, z-.19*radius_z)
    for i in range(6):
        j = (i+1)%6
        for points in ((base[i], shoulders[i], base[j]), (base[j], shoulders[i], shoulders[j]),
                       (shoulders[i], crown, shoulders[j])):
            terrain_triangle(batches, piece, points)


def compose_scenery(batches, bed, banks):
    # headland shoulders meet the channel and its irregular shoreline
    terrain_patch(batches, BED, bed)
    for piece, grid in banks:
        terrain_patch(batches, piece, grid, BANK_BOTTOM)
        # keep decorative rocks beyond the playable strip between the towers
        scree_rock(batches, piece, grid[-3][0], .93, .65, .54, .7)
        scree_rock(batches, piece, grid[-2][-1], .81, .57, .43, 2.4)
    for face in BOX_FACES:
        append_indexed(batches, NEAR_BANK, 0, tuple(NEAR_BANK_GRAVEL[i] for i in face), (0, 1, 2, 0, 2, 3))
    water_x = (-18.,-15.5,-13.3,-10.2,-7.9,-5.6,-3.8,-1.7,0.,2.4,4.0,6.2,8.1,10.6,13.3,15.4,18.)
    # one surface with a scalloped gravel-bank edge and a partly submerged far edge
    water_grid = tuple(tuple((x, .04, z+.32*math.sin(.53*x)+.11*math.sin(1.43*x)) for x in water_x)
                       for z in (6.61, 9.2))
    terrain_patch(batches, WATER, water_grid, skirt_base=None)


def finished_batches(batches):
    result = [(key, batch) for key, batch in sorted(batches.items()) if batch.indices]
    if not set(range(WATER+1)).issubset(piece for (piece, _), _ in result):
        raise ValueError('incomplete gorge meshes')
    return result
