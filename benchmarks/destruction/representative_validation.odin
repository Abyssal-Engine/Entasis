// observable geometry and physical readback, outside every measured native step
package destruction_benchmark

import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

representative_volume :: proc "contextless" (hull: ^simulation.Convex_Hull) -> f64
{
    volume: f64;
    edges: [64][64]u8;
    edge_count: int;
    for face: int = 0; face < int(hull.face_start_indices.length); face += 1
    {
        start: int = int(hull.face_start_indices.memory[face]);
        end: int = int(hull.face_vertex_indices.length);
        if face+1 < int(hull.face_start_indices.length)
        {
            end = int(hull.face_start_indices.memory[face+1]);
        }
        if end-start < 3
        {
            return 0;
        }
        for index: int = start; index < end; index += 1
        {
            a: int = int(hull.face_vertex_indices.memory[index]);
            b: int = int(hull.face_vertex_indices.memory[start if index+1 == end else index+1]);
            if a < 0 || a >= int(hull.point_count) || b < 0 || b >= int(hull.point_count) || a == b || edges[a][b] != 0
            {
                return 0;
            }
            edges[a][b] = 1;
            edge_count += 1;
        }
        a: physics.Vector3 = simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[start]));
        for index: int = start+1; index+1 < end; index += 1
        {
            b: physics.Vector3 = simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[index]));
            c: physics.Vector3 = simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[index+1]));
            volume += (f64(a.x)*(f64(b.y)*f64(c.z)-f64(b.z)*f64(c.y))+
                f64(a.y)*(f64(b.z)*f64(c.x)-f64(b.x)*f64(c.z))+
                f64(a.z)*(f64(b.x)*f64(c.y)-f64(b.y)*f64(c.x)))/6;
        }
    }
    for a: int = 0; a < int(hull.point_count); a += 1
    {
        for b: int = 0; b < int(hull.point_count); b += 1
        {
            if edges[a][b] != edges[b][a]
            {
                return 0;
            }
        }
    }
    if int(hull.point_count)-edge_count/2+int(hull.face_start_indices.length) != 2
    {
        return 0;
    }
    return abs(volume);
}

representative_state_validate :: proc "contextless" (body: physics.Body_State, mass: f64) -> physics.Status
{
    values: [14]f32 = {body.pose.position.x, body.pose.position.y, body.pose.position.z,
        body.pose.orientation.x, body.pose.orientation.y, body.pose.orientation.z, body.pose.orientation.w,
        body.velocity.linear.x, body.velocity.linear.y, body.velocity.linear.z,
        body.velocity.angular.x, body.velocity.angular.y, body.velocity.angular.z, body.local_inertia.inverse_mass};
    for value in values
    {
        if transmute(u32)value&0x7f80_0000 == 0x7f80_0000
        {
            return .Invalid_Description;
        }
    }
    if body.local_inertia.inverse_mass <= 0 || abs(1/f64(body.local_inertia.inverse_mass)-mass) > 2e-4*mass ||
        body.pose.position.y < -0.25 || abs(body.pose.position.x) > 45 || abs(body.pose.position.z) > 45
    {
        return .Invalid_Description;
    }
    q: physics.Quaternion = body.pose.orientation;
    if abs(f64(q.x)*f64(q.x)+f64(q.y)*f64(q.y)+f64(q.z)*f64(q.z)+f64(q.w)*f64(q.w)-1) > 1e-3
    {
        return .Invalid_Description;
    }
    return .Ok;
}

representative_validate :: proc (f: ^Representative_Fixture, expected: int) -> physics.Status
{
    count: int;
    material_mass: f64;
    for &a in f.assets
    {
        if f.spec.module == .Unused
        {
            for parent in a.parents
            {
                body: physics.Body_State;
                status: physics.Status;
                body, status = physics.body_get(&f.world, parent);
                if status != .Ok || representative_state_validate(body, f64(f.spec.group_size)) != .Ok
                {
                    return .Invalid_Description;
                }
                material_mass += f64(f.spec.group_size);
                count += 1;
            }
        }
        else
        {
            for entry, component in a.mapping.entries
            {
                if entry.body == physics.body_handle_invalid()
                {
                    continue;
                }
                range: destruction.Component_Range = a.instances[0].components[component];
                mass: f64;
                for member in a.instances[0].component_members[int(range.start):int(range.start+range.count)]
                {
                    mass += f64(a.asset.chunks[int(member)].mass);
                }
                body: physics.Body_State;
                status: physics.Status;
                body, status = physics.body_get(&f.world, entry.body);
                if status != .Ok || representative_state_validate(body, mass) != .Ok
                {
                    return .Invalid_Description;
                }
                material_mass += mass;
                count += 1;
            }
        }
    }
    stats: physics.World_Stats;
    status: physics.Status;
    stats, status = physics.world_stats(&f.world);
    if status != .Ok || count != expected || stats.active_bodies+stats.sleeping_bodies != expected ||
        material_mass != f64(f.spec.assets*f.spec.chunks)
    {
        return .Invalid_Description;
    }
    return .Ok;
}

// independent f64 inverse, quaternion rotation and angular momentum calculation.
// this oracle does not call the production tensor-inverse/rotation helpers
representative_moments :: proc "contextless" (body: physics.Body_State, origin: physics.Vector3) -> [10]f64
{
    mass: f64 = 1/f64(body.local_inertia.inverse_mass);
    v: [3]f64 = {f64(body.velocity.linear.x), f64(body.velocity.linear.y), f64(body.velocity.linear.z)};
    r: [3]f64 = {f64(body.pose.position.x)-f64(origin.x), f64(body.pose.position.y)-f64(origin.y), f64(body.pose.position.z)-f64(origin.z)};
    inverse: physics.Symmetric3x3 = body.local_inertia.inverse_inertia_tensor;
    a, b, c: f64 = f64(inverse.xx), f64(inverse.yx), f64(inverse.yy);
    d, e, g: f64 = f64(inverse.zx), f64(inverse.zy), f64(inverse.zz);
    determinant: f64 = a*(c*g-e*e)-b*(b*g-d*e)+d*(b*e-c*d);
    tensor: [3][3]f64 = {
        {(c*g-e*e)/determinant, (d*e-b*g)/determinant, (b*e-c*d)/determinant},
        {(d*e-b*g)/determinant, (a*g-d*d)/determinant, (b*d-a*e)/determinant},
        {(b*e-c*d)/determinant, (b*d-a*e)/determinant, (a*c-b*b)/determinant},
    };
    qx, qy, qz, qw: f64 = f64(body.pose.orientation.x), f64(body.pose.orientation.y), f64(body.pose.orientation.z), f64(body.pose.orientation.w);
    rotation: [3][3]f64 = {
        {1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw), 2*(qx*qz+qy*qw)},
        {2*(qx*qy+qz*qw), 1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*qw)},
        {2*(qx*qz-qy*qw), 2*(qy*qz+qx*qw), 1-2*(qx*qx+qy*qy)},
    };
    omega: [3]f64 = {f64(body.velocity.angular.x), f64(body.velocity.angular.y), f64(body.velocity.angular.z)};
    local_omega, local_momentum, angular: [3]f64;
    for row: int = 0; row < 3; row += 1
    {
        for column: int = 0; column < 3; column += 1
        {
            local_omega[row] += rotation[column][row]*omega[column];
        }
    }
    for row: int = 0; row < 3; row += 1
    {
        for column: int = 0; column < 3; column += 1
        {
            local_momentum[row] += tensor[row][column]*local_omega[column];
        }
    }
    for row: int = 0; row < 3; row += 1
    {
        for column: int = 0; column < 3; column += 1
        {
            angular[row] += rotation[row][column]*local_momentum[column];
        }
    }
    return {mass, mass*r[0], mass*r[1], mass*r[2], mass*v[0], mass*v[1], mass*v[2],
        angular[0]+mass*(r[1]*v[2]-r[2]*v[1]), angular[1]+mass*(r[2]*v[0]-r[0]*v[2]), angular[2]+mass*(r[0]*v[1]-r[1]*v[0])};
}
