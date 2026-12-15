"""Build the editable Padel Studio rig and its local web export."""
from pathlib import Path
import heapq
import math

import bpy
import bmesh
from mathutils import Matrix, Quaternion, Vector
from mathutils.geometry import delaunay_2d_cdt

ROOT = Path(__file__).resolve().parents[1]
FPS = 100
PRE_STEP = 60
SWING_PHASES = [("Set up", 0), ("Load", 66), ("Brush up", 125), ("Follow-through", 143)]
PHASES = [("Read the lob", 0), *((name,frame+PRE_STEP) for name,frame in SWING_PHASES)]
RECOVERY_END = 328 + PRE_STEP
CONTACT = dict(PHASES)["Brush up"]
BALL_RADIUS = .0335


def v(xyz):
    """Court coordinates to Blender's right-handed Z-up coordinates."""
    x, y, z = xyz
    return Vector((x, -z, y))


def smooth(a, b, x):
    s = min(1, max(0, (x - a) / (b - a)))
    return s * s * (3 - 2 * s)


def keycurve(keys, frame, column):
    """Time-weighted Hermite interpolation through the authored targets."""
    if frame <= keys[0][0]:
        return keys[0][column]
    if frame >= keys[-1][0]:
        return keys[-1][column]
    i = next(i for i, key in enumerate(keys) if key[0] > frame)
    a, b = keys[i - 1], keys[i]
    p, n = keys[max(0, i - 2)], keys[min(len(keys) - 1, i + 1)]
    dt = b[0] - a[0]
    t = (frame - a[0]) / dt
    x, y = a[column], b[column]
    m = (y - p[column]) * (dt / (b[0] - p[0])) if p is not a else x * 0
    q = (n[column] - x) * (dt / (n[0] - a[0])) if n is not b else y * 0
    return x * (1 - smooth(0, 1, t)) + y * smooth(0, 1, t) + m * t * (1 - t)**2 + q * t*t * (t - 1)


def rotation_curve(keys):
    """Time-weighted spherical Bézier controls keep angular velocity continuous."""
    frames, rotations, tangents = [], [], []
    for frame, _, _, direction, normal in keys:
        along = direction.normalized()
        face = (normal - along*normal.dot(along)).normalized()
        q = Matrix((along.cross(face),along,face)).transposed().to_quaternion()
        if rotations:
            q.make_compatible(rotations[-1])
        frames.append(frame)
        rotations.append(q)
    zero = Vector((0,0,0))
    for i, q in enumerate(rotations):
        if i in (0,len(rotations)-1):
            tangents.append(zero)
            continue
        inverse = q.inverted()
        a = (inverse @ rotations[i-1]).to_exponential_map() / (frames[i]-frames[i-1])
        b = (inverse @ rotations[i+1]).to_exponential_map() / (frames[i+1]-frames[i])
        tangents.append((b-a)*.5)

    def evaluate(frame):
        if frame <= frames[0]:
            return rotations[0]
        if frame >= frames[-1]:
            return rotations[-1]
        j = next(j for j, value in enumerate(frames) if value > frame)
        i = j - 1
        a, b = rotations[i], rotations[j]
        dt = frames[j] - frames[i]
        t = (frame - frames[i])/dt
        m = a @ Quaternion(tangents[i]*(dt/3))
        n = b @ Quaternion(tangents[j]*(-dt/3))
        mid = m.slerp(n,t)
        return a.slerp(m,t).slerp(mid,t).slerp(mid.slerp(n.slerp(b,t),t),t)
    return evaluate


def aim_ik(top, end, pole, a, b):
    """Analytic two-link solution with a pole in court space and a fixed reach."""
    axis = end - top
    length = max(abs(a - b) + .002, min(a + b - .004, axis.length))
    axis.normalize()
    bend = (pole - axis * pole.dot(axis)).normalized()
    along = (a*a + length*length - b*b) / (2 * length)
    return top + axis * along + bend * math.sqrt(max(0, a*a - along*along)), top + axis * length


def hinge_basis(along, normal):
    """Orthonormal axes shared by the upper arm and the elbow hinge."""
    return Matrix((normal,along,normal.cross(along))).transposed().to_quaternion()


def axis_roll(along, reference, target, previous):
    roll = math.atan2(along.dot(reference.cross(target)),reference.dot(target))
    return roll if previous is None else previous+math.remainder(roll-previous,math.tau)


def soft_limit(angle, limit, margin=math.radians(7)):
    """Round the last few degrees of joint travel to avoid sudden stops."""
    excess = abs(angle)-limit
    if excess <= -margin:
        return angle
    return math.copysign(limit-min(0,excess-margin)**2/(4*margin),angle)


def hitting_arm(bones, poses, shoulder, upper, forearm, requested_hand, chest, previous_roll):
    """Pose a fixed-length elbow hinge and distribute racket roll down the forearm."""
    upper_bone, lower_bone, twist_bone, hand = (
        bones[name].bone for name in ('Upper arm.R','Forearm.R','Forearm twist.R','Hand.R'))
    upper = upper.normalized()
    normal = upper.cross(forearm).normalized()
    flex = soft_limit(max(math.radians(24),upper.angle(forearm)),math.radians(128))
    forearm = Quaternion(normal,flex) @ upper
    elbow = shoulder+upper*upper_bone.length
    wrist = elbow+forearm*lower_bone.length
    rest_upper = (lower_bone.head_local-upper_bone.head_local).normalized()
    rest_lower = (hand.head_local-lower_bone.head_local).normalized()
    rest_normal = rest_upper.cross(rest_lower).normalized()
    upper_delta = hinge_basis(upper,normal) @ hinge_basis(rest_upper,rest_normal).inverted()
    lower_delta = hinge_basis(forearm,normal) @ hinge_basis(rest_lower,rest_normal).inverted()
    poses[upper_bone.name] = matrix(shoulder,upper_delta @ upper_bone.matrix_local.to_quaternion())
    poses[lower_bone.name] = matrix(elbow,lower_delta @ lower_bone.matrix_local.to_quaternion())

    forward, cross = Vector((0,1,0)), Vector((1,0,0))
    neutral = lower_delta @ hand.matrix_local.to_quaternion()
    neutral = (neutral @ forward).rotation_difference(forearm) @ neutral
    requested_axis = requested_hand @ forward
    bend = forearm.rotation_difference(requested_axis)
    desired_cross = bend.inverted() @ (requested_hand @ cross)
    neutral_cross = neutral @ cross
    roll = axis_roll(forearm,neutral_cross,desired_cross,previous_roll[0])
    # Keep the neutral wrist over the forearm and let the distal skin share its rotation.
    twist_limit = math.radians(105)
    twist = soft_limit(roll,twist_limit)
    wrist_limit = math.radians(27)
    wrist_bend = Quaternion(bend.axis,soft_limit(bend.angle,wrist_limit))
    rolled_hand = Quaternion(forearm,twist) @ neutral
    poses[hand.name] = matrix(wrist,wrist_bend @ rolled_hand)

    # Keep the math hinge exact. The deformation bones carry a milder shoulder
    # roll and let the distal forearm turn toward the grip without wringing skin.
    shoulder_skin = (chest @ rest_upper).rotation_difference(upper) @ chest
    humeral_roll = math.radians(22)*upper.z
    shoulder_skin = Quaternion(upper,humeral_roll) @ shoulder_skin
    forearm_skin = Quaternion(normal,flex) @ shoulder_skin @ Quaternion(rest_normal,-rest_upper.angle(rest_lower))
    shoulder_blend = chest.slerp(shoulder_skin,.5)
    poses['Shoulder skin.R'] = matrix(shoulder,shoulder_blend @ upper_bone.matrix_local.to_quaternion())
    poses['Upper arm skin.R'] = matrix(shoulder,shoulder_skin @ upper_bone.matrix_local.to_quaternion())
    poses['Forearm skin.R'] = matrix(elbow,forearm_skin @ lower_bone.matrix_local.to_quaternion())
    skin_hand = forearm_skin @ hand.matrix_local.to_quaternion()
    skin_hand = (skin_hand @ forward).rotation_difference(forearm) @ skin_hand
    skin_roll = axis_roll(forearm,skin_hand @ cross,rolled_hand @ cross,previous_roll[1])
    distal_roll = soft_limit(skin_roll,twist_limit)*.80
    twist_start = elbow+forearm_skin @ (twist_bone.head_local-lower_bone.head_local)
    poses[twist_bone.name] = matrix(twist_start,Quaternion(forearm,distal_roll)
                                    @ forearm_skin @ twist_bone.matrix_local.to_quaternion())
    return roll,skin_roll


def matrix(position, rotation):
    return Matrix.Translation(position) @ rotation.to_matrix().to_4x4()


def material(name, color, roughness=.5, metalness=0):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, 1)
    mat.use_nodes = True
    pbr = mat.node_tree.nodes.get('Principled BSDF')
    pbr.inputs['Base Color'].default_value = mat.diffuse_color
    pbr.inputs['Metallic'].default_value = metalness
    pbr.inputs['Roughness'].default_value = roughness
    return mat


def new_mesh(name, verts, faces, materials, parent, material_indices=None, smooth_shade=False):
    data = bpy.data.meshes.new(name)
    data.from_pydata(verts, [], faces)
    data.update()
    obj = bpy.data.objects.new(name, data)
    bpy.context.collection.objects.link(obj)
    obj.parent = parent
    for mat in materials:
        data.materials.append(mat)
    for polygon in data.polygons:
        if material_indices is not None:
            polygon.material_index = material_indices[polygon.index]
        polygon.use_smooth = smooth_shade
    # Clean face winding before glTF export.
    edit = bmesh.new()
    edit.from_mesh(data)
    bmesh.ops.recalc_face_normals(edit, faces=list(edit.faces))
    edit.to_mesh(data)
    edit.free()
    return obj


def tube(name, points, radius, mat, parent, sides=8, closed=True):
    verts, faces = [], []
    for i, p in enumerate(points):
        previous = points[i-1] if closed or i else p
        following = points[(i+1) % len(points)] if closed or i+1 < len(points) else p
        tangent = (following-previous).normalized()
        normal = tangent.cross(Vector((0, 0, 1)))
        if normal.length < .01:
            normal = tangent.cross(Vector((1, 0, 0)))
        normal.normalize()
        cross = tangent.cross(normal)
        for j in range(sides):
            angle = math.tau*j/sides
            verts.append(p + radius * (math.cos(angle)*normal + math.sin(angle)*cross))
            if closed or i+1 < len(points):
                a, b, c = i*sides+j, i*sides+(j+1)%sides, ((i+1)%len(points))*sides
                faces.append((a, b, c+(j+1)%sides, c+j))
    if not closed:
        faces.extend((tuple(reversed(range(sides))),tuple(range(len(verts)-sides,len(verts)))))
    return new_mesh(name, verts, faces, [mat], parent, smooth_shade=True)


def cylinder(name, rings, mat, parent):
    sides = 28
    verts = [(r*math.cos(j*math.tau/sides), y, r*math.sin(j*math.tau/sides))
             for y, r in rings for j in range(sides)]
    faces = [tuple(reversed(range(sides))), tuple(range(len(verts)-sides, len(verts)))]
    for i in range(len(rings)-1):
        for j in range(sides):
            a, b = i*sides+j, i*sides+(j+1)%sides
            faces.append((a, a+sides, b+sides, b))
    return new_mesh(name, verts, faces, [mat], parent, smooth_shade=True)


def grip_hand(body, rig, grip_to_rest):
    """Model the right hand around the handle in its final gripping pose."""
    wrist_height = 1.010
    edit = bmesh.new()
    edit.from_mesh(body.data)
    region = [element for sequence in (edit.verts, edit.edges, edit.faces)
              for element in sequence
              if (element.co.x > .26 if isinstance(element,bmesh.types.BMVert)
                  else all(vertex.co.x > .26 for vertex in element.verts))]
    cut = bmesh.ops.bisect_plane(
        edit, geom=region, dist=.000001,
        plane_co=(0,0,wrist_height), plane_no=(0,0,1),
    )
    rim = {vertex for edge in cut['geom_cut'] if isinstance(edge,bmesh.types.BMEdge)
           for vertex in edge.verts}
    rim = list({tuple(vertex.co):vertex.co.copy() for vertex in rim}.values())
    center = sum(rim,Vector((0,0,0))) / len(rim)
    rim.sort(key=lambda point: math.atan2(point.y-center.y,point.x-center.x))
    bmesh.ops.delete(edit, geom=[vertex for vertex in edit.verts
                                 if vertex.co.x > .26 and .78 < vertex.co.z < wrist_height-.000001],
                     context='VERTS')
    edit.to_mesh(body.data)
    edit.free()

    vertices, faces = [], []

    def rings(profiles):
        sides = len(profiles[0])
        first = len(vertices)
        vertices.extend(point for profile in profiles for point in profile)
        faces.append(tuple(first+i for i in reversed(range(sides))))
        for i in range(len(profiles)-1):
            low = first+i*sides
            for j in range(sides):
                a, b = low+j, low+(j+1)%sides
                faces.append((a,b,b+sides,a+sides))
        end = first+(len(profiles)-1)*sides
        faces.append(tuple(end+i for i in range(sides)))

    def digit(keys):
        # Elliptical sections follow the joints and taper into a rounded pad.
        stations = [(i,Vector((x,y,z)),Vector((radius,thickness)))
                    for i,(x,y,z,radius,thickness) in enumerate(keys)]
        steps = (len(stations)-1)*5
        profiles = []
        for i in range(steps+1):
            t = i/5
            point = keycurve(stations,t,1)
            radius,thickness = keycurve(stations,t,2)
            before = keycurve(stations,max(0,t-.05),1)
            after = keycurve(stations,min(len(stations)-1,t+.05),1)
            tangent = (after-before).normalized()
            across = (Vector((0,1,0))-tangent*tangent.y).normalized()
            radial = tangent.cross(across)
            profiles.append([point + math.cos(angle)*radius*radial + math.sin(angle)*thickness*across
                             for angle in (math.tau*j/16 for j in range(16))])
        rings(profiles)

    # The palm runs diagonally from the wrist to the outer knuckles.
    palm_center = Vector((.030,-.003,-.002))
    palm_tilt = Quaternion((0,0,1),.30)
    palm = []
    for i in range(1,16):
        latitude = math.pi*i/16
        palm.append([palm_center + palm_tilt @ Vector((
            .025*math.sin(latitude)*math.cos(angle), -.050*math.cos(latitude),
            .026*math.sin(latitude)*math.sin(angle)))
            for angle in (math.tau*j/24 for j in range(24))])
    rings(palm)

    # The trigger finger sits above the other fingers. All four follow the shaft.
    for level, scale, reach in ((.032,.98,1),(.009,1,1),(-.012,.93,.91),(-.031,.81,.76)):
        digit([
            (.034,level-.005,-.014,.011*scale,.010*scale),
            (.018,level,-.027,.011*scale,.009*scale),
            (-.003,level+.002,-.027,.010*scale,.0088*scale),
            (-.022,level+.002,-.014,.0095*scale,.0086*scale),
            (-.024,level+.001,.005,.009*scale,.0082*scale),
            (-.015,level,.019*reach,.0082*scale,.0078*scale),
            (-.006,level-.002,.022*reach,.0046*scale,.0052*scale),
            (-.002,level-.003,.022*reach,.0008,.001),
        ])
    digit([
        (.042,-.030,.010,.014,.014),
        (.035,-.017,.026,.014,.013),
        (.021,.001,.031,.011,.010),
        (.003,.016,.028,.0094,.009),
        (-.009,.025,.023,.0084,.008),
        (-.015,.029,.019,.0045,.005),
        (-.017,.030,.018,.001,.001),
    ])

    # Match the textured forearm cross-section at the join and blend into the palm.
    to_grip = grip_to_rest.inverted()
    cuff = []
    for travel,size in ((-.007,1.02),(.003,.99),(.021,.92),(.044,.85),(.067,.65)):
        target = to_grip @ (center+Vector((0,0,-travel)))
        target = target.lerp(palm_center,smooth(.006,.069,travel)*.75)
        cuff.append([target + to_grip.to_3x3() @ ((point-center)*size) for point in rim])
    rings(cuff)

    skin_tone = material('Grip hand skin',(.679,.419,.314),.57)
    hand = new_mesh('Right hand · padel grip',vertices,faces,[skin_tone],None,smooth_shade=True)
    bpy.ops.object.select_all(action='DESELECT')
    hand.select_set(True)
    bpy.context.view_layer.objects.active = hand
    hand.data.remesh_voxel_size = .00135
    bpy.ops.object.voxel_remesh()
    polish = hand.modifiers.new('Soften skin junctions','SMOOTH')
    polish.factor, polish.iterations = .75, 4
    bpy.ops.object.modifier_apply(modifier=polish.name)
    simplify = hand.modifiers.new('Reduce exported skin triangles','DECIMATE')
    simplify.ratio = .46
    bpy.ops.object.modifier_apply(modifier=simplify.name)
    for vertex in hand.data.vertices:
        vertex.co = grip_to_rest @ vertex.co

    # Bridge the wrist to the exact forearm boundary without overlapping shells.
    edit = bmesh.new()
    edit.from_mesh(hand.data)
    cut_height = 1.001
    bmesh.ops.bisect_plane(
        edit, geom=[*edit.verts,*edit.edges,*edit.faces], dist=.000001,
        plane_co=(0,0,cut_height), plane_no=(0,0,1), clear_outer=True,
    )
    opening = [edge for edge in edit.edges if edge.is_boundary]
    join = [edit.verts.new(point) for point in rim]
    edge_loop = [edit.edges.new((vertex,join[(i+1)%len(join)])) for i,vertex in enumerate(join)]
    bmesh.ops.bridge_loops(edit, edges=opening+edge_loop)
    bmesh.ops.recalc_face_normals(edit, faces=list(edit.faces))
    edit.to_mesh(hand.data)
    edit.free()

    hand.parent = rig
    armature = hand.modifiers.new('Athlete skeleton','ARMATURE')
    armature.object = rig
    groups = {name:hand.vertex_groups.new(name=name)
              for name in ('Hand.R','Forearm twist.R','Forearm skin.R')}
    for polygon in hand.data.polygons:
        polygon.use_smooth = True
    for vertex in hand.data.vertices:
        height = vertex.co.z
        palm_weight = 1-smooth(.970,1.036,height)
        twist_weight = 1-smooth(1.032,1.129,height)
        weights = (palm_weight,(1-palm_weight)*twist_weight,(1-palm_weight)*(1-twist_weight))
        for group,weight in zip(groups.values(),weights):
            if weight > 0:
                group.add([vertex.index],weight,'REPLACE')
    return [to_grip @ (center+(point-center)*1.045+Vector((0,0,-.004))) for point in rim]


def racket(parent, wrist_loop):
    carbon = material("Satin carbon", (.013, .028, .048), .39, .23)
    wall = material("Bore walls and edge", (.036, .064, .081), .58, .24)
    lime = material("Lime bumper", (.49, .85, .022), .38)
    teal = material("Teal inlay", (.014, .44, .42), .4)
    grip = material("Ivory overgrip", (.68, .69, .58), .72)
    wrap = material("Overgrip stitch", (.33, .39, .31), .82)
    belt = material("Wrist lanyard", (.028, .044, .051), .87)

    def cubic(points, n=30):
        a,b,c,d = [Vector(point) for point in points]
        return [tuple((1-t)**3*a+3*(1-t)**2*t*b+3*(1-t)*t*t*c+t**3*d)
                for t in (i/n for i in range(n))]

    right = cubic([(0, .135), (.149, .135), (.170, -.031), (.052, -.137)])
    right += cubic([(.052, -.137), (.034, -.153), (.029, -.172), (.017, -.180)], 13)
    right.append((.017, -.180))
    factor = .126 / max(x for x, _ in right)
    right = [(x*factor, y) for x, y in right]
    outline = right + [(-x, y) for x, y in reversed(right[1:])]
    throat = [(-.053, -.087), (.053, -.087), (.043, -.104),
              (.007, -.155), (0, -.160), (-.007, -.155), (-.043, -.104)]
    holes = [throat]
    for row in range(-4, 7):
        for col in range(-6, 7):
            x, y = col*.017, row*.017
            if (x/.108)**2 + ((y-.022)/.104)**2 >= 1:
                continue
            holes.append([(x+.0052*math.cos(j*math.tau/12), y+.0052*math.sin(j*math.tau/12))
                          for j in range(12)])
    loops = [outline, *holes]
    verts, edges = [], []
    for loop in loops:
        offset = len(verts)
        verts.extend(loop)
        edges.extend((offset+j, offset+(j+1)%len(loop)) for j in range(len(loop)))

    def contains(poly, x, y):
        return sum((a[1] > y) != (b[1] > y)
                   and x < a[0] + (b[0]-a[0])*(y-a[1])/(b[1]-a[1])
                   for a, b in zip(poly, poly[1:] + poly[:1])) % 2

    points, _, triangles, origins, _, _ = delaunay_2d_cdt(verts, edges, [], 0, .000001)
    panels = []
    for tri in triangles:
        x, y = sum((points[i] for i in tri), Vector((0, 0))) / len(tri)
        if contains(outline, x, y) and not any(contains(hole, x, y) for hole in holes):
            panels.append(tri)
    n = len(points)
    head_y = .241
    half_depth = .017
    geometry = [(p.x, p.y+head_y, z) for z in (-half_depth, half_depth) for p in points]
    faces = [tuple(reversed(t)) for t in panels] + [tuple(i+n for i in t) for t in panels]
    index = {source: i for i, original in enumerate(origins) for source in original}
    panels_count = len(faces)
    for edge in edges:
        a, b = map(index.__getitem__, edge)
        faces.append((a,b,b+n,a+n))
    new_mesh("Perforated teardrop and open bridge", geometry, faces, [carbon, wall],
             parent, [0]*panels_count + [1]*len(edges))

    for face_z in (-half_depth, half_depth):
        tube("Lime bevel", [Vector((x, y+head_y, face_z)) for x, y in outline], .002, lime, parent)
        for sign in (-1, 1):
            # A laid-in accent just inside the edge above each arm of the throat.
            points = [(sign*x, y+head_y, face_z + math.copysign(.0005, face_z))
                      for x, y in [(.103,-.030),(.110,-.026),(.095,-.065),(.066,-.108),(.054,-.114)]]
            new_mesh("Throat inlay", points, [(0,1,2,3,4)], [teal], parent)
    cylinder("Wrapped handle", [(-.060,.0135),(-.057,.0155),(.049,.0142),(.065,.0135)], grip, parent)
    cylinder("Handle collar", [(.050,.0145),(.053,.018),(.064,.017),(.068,.015)], lime, parent)
    cylinder("Flared butt cap", [(-.074,.016),(-.071,.019),(-.059,.0185),(-.056,.016)], carbon, parent)
    # A shallow sculpted diagonal at each turn of the grip.
    for i in range(10):
        y = -.054+i*.0107
        tube("Overgrip wrap", [Vector((.015*math.cos(a), y+.0024*math.sin(a), .015*math.sin(a)))
                              for a in (j*math.tau/24 for j in range(24))], .00065, wrap, parent, 5)
    knot = min(wrist_loop,key=lambda point: point.y)
    tube("Wrist loop",wrist_loop,.0021,belt,parent)
    tube("Wrist loop tether", [Vector((0,-.073,0)),Vector((.008,-.083,.004)),
         (knot+Vector((.008,-.083,.004)))*.5+Vector((0,-.006,.002)),knot],.0021,belt,parent,closed=False)
    for name, pos in [("RacketHead", (0,head_y,0)),
                      ("ContactSurface", (.025,head_y+.033,half_depth)),
                      ("ContactNormal", (.025,head_y+.033,half_depth+.050))]:
        marker = bpy.data.objects.new(name, None)
        bpy.context.collection.objects.link(marker)
        marker.parent = parent
        marker.location = pos
        marker.empty_display_size = .012


def arm_membership(mesh):
    """Separate the arm from the torso along the welded source surface."""
    index_by_position, points, indices = {}, [], []
    for vertex in mesh.vertices:
        key = tuple(round(component,5) for component in vertex.co)
        if key not in index_by_position:
            index_by_position[key] = len(points)
            points.append(vertex.co.copy())
        indices.append(index_by_position[key])
    neighbors = [{} for _ in points]
    for edge in mesh.edges:
        a,b = (indices[i] for i in edge.vertices)
        if a != b:
            distance = (points[a]-points[b]).length
            neighbors[a][b] = neighbors[b][a] = distance

    def distances(seed):
        queue = [(0,i) for i,(x,_,y) in enumerate(points) if seed(abs(x),y)]
        dist = [math.inf] * len(points)
        for _,i in queue:
            dist[i] = 0
        heapq.heapify(queue)
        while queue:
            value,i = heapq.heappop(queue)
            if value != dist[i]:
                continue
            for j,length in neighbors[i].items():
                candidate = value + length
                if candidate < dist[j]:
                    dist[j] = candidate
                    heapq.heappush(queue,(candidate,j))
        return dist

    arms = distances(lambda x,y: x>.282 and .860<y<1.082)
    torso = distances(lambda x,y: x<.14 and 1.01<y<1.50)
    weights, soften = [], []
    for (x,_,y),arm_distance,torso_distance in zip(points,arms,torso):
        x = abs(x)
        limb_bias = smooth(.156+max(0,1.38-y)*.34,.244+max(0,1.38-y)*.29,x)
        surface_bias = torso_distance-arm_distance+.86*max(0,y-1.22)+.90*(x-.215)
        if math.isfinite(surface_bias):
            limb_bias = smooth(-.12,.14,surface_bias)
        torso_level = smooth(1.09,1.18,y)
        arm_w = (1-torso_level)*smooth(.225,.278,x)+torso_level*limb_bias
        arm_w *= smooth(.74,.795,y)*(1-smooth(1.48,1.63,y))
        arm_w *= smooth(.135,.215,x+max(0,1.40-y)*.20)
        strength = .78*smooth(.125,.20,x)*smooth(1.12,1.22,y)*(1-smooth(1.48,1.58,y))
        weights.append(arm_w)
        soften.append(strength)
    for _ in range(10):
        next_weights = weights.copy()
        for i,strength in enumerate(soften):
            if strength and neighbors[i]:
                mean = sum(weights[j] for j in neighbors[i])/len(neighbors[i])
                next_weights[i] += strength*(mean-weights[i])
        weights = next_weights
    return [weights[i] for i in indices]


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = 'METRIC'
    scene.render.fps = FPS
    scene.frame_start, scene.frame_end = PHASES[0][1], RECOVERY_END
    scene['phases'] = [frame / FPS for _, frame in PHASES]
    scene['ballRadius'] = BALL_RADIUS
    for name, frame in PHASES:
        scene.timeline_markers.new(name, frame=frame)
    scene.timeline_markers.new("Recovery complete", frame=RECOVERY_END)

    bpy.ops.import_scene.gltf(filepath=str(ROOT / "assets/Mint-athlete.glb"))
    body = next(obj for obj in bpy.context.selected_objects if obj.type == 'MESH')
    body.name = "Mint athlete"
    body.data.name = "Mint athlete with deform weights"
    mesh = body.data
    source_normals = { (polygon.index,mesh.loops[i].vertex_index): mesh.corner_normals[i].vector.copy()
                       for polygon in mesh.polygons for i in polygon.loop_indices }
    floor = min(vertex.co.z for vertex in mesh.vertices)
    for vertex in mesh.vertices:
        vertex.co.x *= -1  # Retain anatomy while assigning positive court X to the hitting arm.
        vertex.co.z -= floor
    mesh.flip_normals()
    normals = [None] * len(mesh.loops)
    for polygon in mesh.polygons:
        for index in polygon.loop_indices:
            normal = source_normals[polygon.index,mesh.loops[index].vertex_index]
            normals[index] = (-normal.x,normal.y,normal.z)
    mesh.normals_split_custom_set(normals)
    arm_weights = arm_membership(mesh)
    for skin_material in mesh.materials:
        tree = skin_material.node_tree
        pbr = next(node for node in tree.nodes if node.type == 'BSDF_PRINCIPLED')
        for link in list(pbr.inputs['Metallic'].links):
            tree.links.remove(link)
        pbr.inputs['Metallic'].default_value = 0
        for node in tree.nodes:
            if node.type == 'NORMAL_MAP':
                node.inputs['Strength'].default_value = .35

    arm = bpy.data.armatures.new("Kick smash skeleton")
    rig = bpy.data.objects.new("Athlete rig", arm)
    bpy.context.collection.objects.link(rig)
    rig.show_in_front = True
    arm.display_type = 'STICK'
    rig['phases'] = [frame / FPS for _, frame in PHASES]
    rig['ballRadius'] = BALL_RADIUS
    rig['authoring'] = "Illustrative right-handed swing. Editable deform keys baked from fixed-length arm and leg targets."
    bpy.context.view_layer.objects.active = rig
    bpy.ops.object.mode_set(mode='EDIT')

    def bone(name, a, b, parent=None):
        obj = arm.edit_bones.new(name)
        obj.head, obj.tail = v(a), v(b)
        if parent:
            obj.parent = arm.edit_bones[parent]
        return obj

    pelvis = (0,.944,-.014)
    abs_top = (0,1.140,-.016)
    chest_top = (0,1.459,-.032)
    neck_top = (0,1.640,-.029)
    bone("Pelvis", pelvis, abs_top)
    bone("Spine", abs_top, (0,1.291,-.030), "Pelvis")
    bone("Chest", (0,1.291,-.030), chest_top, "Spine")
    bone("Neck", chest_top, neck_top, "Chest")
    bone("Head", neck_top, (0,1.880,-.015), "Neck")

    fingers = {"Index": (.027,.910,.093), "Middle": (.005,.906,.098),
               "Ring": (-.018,.909,.087), "Little": (-.041,.918,.073)}
    for side, sign in [('R',1),('L',-1)]:
        def signed(x, y, z):
            return sign*x,y,z
        def limb(name, a, b, parent):
            bone(name + '.' + side, signed(*a), signed(*b), parent)
        clav = (.057,1.457,-.037)
        shoulder = (.215,1.472,-.061)
        elbow = (.309,1.205,-.080)
        wrist = (.354,1.002,-.016)
        limb("Clavicle", clav, shoulder, "Chest")
        limb("Upper arm", shoulder, elbow, 'Clavicle.'+side)
        limb("Forearm", elbow, wrist, 'Upper arm.'+side)
        limb("Shoulder skin", shoulder, elbow, 'Clavicle.'+side)
        if side == 'R':
            limb("Upper arm skin", shoulder, elbow, 'Upper arm.'+side)
            limb("Forearm skin", elbow, wrist, 'Forearm.'+side)
        twist = tuple(Vector(elbow).lerp(Vector(wrist),.64)) if side == 'R' else (.332,1.070,-.027)
        limb("Forearm twist", twist, wrist, 'Forearm.'+side)
        limb("Hand", wrist, (.363,.906,-.006), 'Forearm.'+side)
        if side == 'L':
            for digit, (z,y,length) in fingers.items():
                limb(digit+".01", (.371,y,z), (.365,y-length*.48,z), "Hand."+side)
                limb(digit+".02", (.365,y-length*.48,z), (.348,y-length,z*.85), digit+".01."+side)
            limb("Thumb.01", (.341,.968,.032), (.322,.933,.049), "Hand."+side)
            limb("Thumb.02", (.322,.933,.049), (.296,.890,.048), "Thumb.01."+side)
        hip, knee, ankle, toe = (.118,.939,-.014), (.135,.505,-.016), (.180,.120,-.067), (.190,.047,.124)
        limb("Thigh", hip, knee, "Pelvis")
        limb("Shin", knee, ankle, "Thigh."+side)
        limb("Foot", ankle, toe, "Shin."+side)
        limb("Toe", toe, (.195,.037,.188), "Foot."+side)

    bpy.ops.object.mode_set(mode='OBJECT')
    bones = rig.pose.bones
    body.parent = rig
    skin = body.modifiers.new("Athlete skeleton", 'ARMATURE')
    skin.object = rig

    groups = {bone.name:body.vertex_groups.new(name=bone.name) for bone in bones}
    for vertex in body.data.vertices:
        x, z, y = vertex.co
        z *= -1
        side = '.R' if x > 0 else '.L'
        x = abs(x)
        arm_w = arm_weights[vertex.index]
        leg_w = (1-arm_w) * (1-smooth(.79,.99,y))
        body_w = 1-arm_w-leg_w
        head_w = smooth(1.54,1.665,y)
        neck_w = smooth(1.44,1.58,y)
        chest_w = smooth(1.23,1.36,y)
        spine_w = smooth(1.00,1.18,y)
        upper = 1-smooth(1.395,1.526,y)*(1-smooth(.230,.275,x))
        elbow_w = 1-smooth(1.145,1.261,y-.16*(x-.309))
        hand_w = 1-smooth(.970,1.036,y)
        twist_w = 1-smooth(1.032,1.129,y)
        shin_w = 1-smooth(.454,.569,y)
        foot_w = 1-smooth(.085,.156,y)
        toe_w = smooth(.070,.155,z)*foot_w
        weights = {"Pelvis": body_w*(1-spine_w), "Spine":body_w*(spine_w-chest_w),
                   "Chest":body_w*(chest_w-neck_w), "Neck":body_w*(neck_w-head_w),
                   "Head":body_w*head_w, "Clavicle"+side:arm_w*(1-upper),
                   "Upper arm"+side:arm_w*upper*(1-elbow_w),
                   "Forearm"+side:arm_w*upper*elbow_w*(1-hand_w)*(1-twist_w),
                   "Forearm twist"+side:arm_w*upper*elbow_w*(1-hand_w)*twist_w,
                   "Hand"+side:arm_w*upper*elbow_w*hand_w,
                   "Thigh"+side:leg_w*(1-shin_w), "Shin"+side:leg_w*(shin_w-foot_w),
                   "Foot"+side:leg_w*(foot_w-toe_w), "Toe"+side:leg_w*toe_w}
        # Share the shoulder arc between torso, armpit and deltoid on both sides.
        shoulder_blend = smooth(1.20,1.34,y)
        for name in ('Pelvis','Spine','Chest','Neck','Head'):
            weights[name] *= 1-shoulder_blend*arm_w
        for name in ('Clavicle','Upper arm','Forearm','Forearm twist','Hand'):
            weights[name+side] *= 1-shoulder_blend*(1-arm_w)
        weights['Shoulder skin'+side] = 2*shoulder_blend*arm_w*(1-arm_w)
        chest_share = weights["Spine"]*shoulder_blend
        weights["Spine"] -= chest_share
        weights["Chest"] += chest_share
        if side == '.R':
            weights["Upper arm skin.R"] = weights.pop("Upper arm.R")
            weights["Forearm skin.R"] = weights.pop("Forearm.R")
        # Fit the single source hand mesh to the thumb and four fingerprint-side strips.
        if side == '.L' and x > .274 and y < .978 and y > .79:
            digit = min(fingers, key=lambda name: abs(z-fingers[name][0]))
            dz, start, length = fingers[digit]
            finger_weight = (1-smooth(start-.019,start+.019,y))*smooth(.316,.347,x)
            thumb_weight = smooth(.020,.042,z)*(1-smooth(.310,.353,x))*smooth(.856,.893,y)*(1-smooth(.952,.977,y))
            palm_weight = weights["Hand"+side]
            pad = smooth(.014,.040,start-y)
            thumb_pad = 1-smooth(.910,.944,y)
            weights[digit+".01"+side] = palm_weight*finger_weight*(1-pad)*(1-thumb_weight)
            weights[digit+".02"+side] = palm_weight*finger_weight*pad*(1-thumb_weight)
            weights["Thumb.01"+side] = palm_weight*thumb_weight*(1-thumb_pad)
            weights["Thumb.02"+side] = palm_weight*thumb_weight*thumb_pad
            weights["Hand"+side] = palm_weight*(1-finger_weight)*(1-thumb_weight)
        strongest = sorted(((value, key) for key,value in weights.items() if value > .0001), reverse=True)[:4]
        total = sum(value for value, _ in strongest)
        for value, key in strongest:
            groups[key].add([vertex.index], value/total, 'REPLACE')

    fingers_direction = Vector((-.58,.81,-.08)).normalized()
    palm_in = Vector((0,-.10,.99))
    palm_in = (palm_in - fingers_direction * palm_in.dot(fingers_direction)).normalized()
    rest_rotation = Matrix((-palm_in, fingers_direction.cross(palm_in), -fingers_direction)).transposed().to_quaternion()
    hand = bones["Hand.R"]
    socket_offset = v((-.027,-.070,-.004)) + rest_rotation.inverted() @ Vector((-.024,.009,-.022))
    grip = bpy.data.objects.new("GripSocket.R", None)
    bpy.context.collection.objects.link(grip)
    grip.empty_display_size = .045
    grip.parent = rig
    grip.parent_type = 'BONE'
    grip.parent_bone = hand.name
    grip_to_rest = matrix(hand.bone.head_local+socket_offset, rest_rotation.inverted())
    grip.matrix_basis = (hand.bone.matrix_local @ Matrix.Translation((0,hand.bone.length,0))).inverted() @ grip_to_rest
    wrist_loop = grip_hand(body,rig,grip_to_rest)
    racket(grip,wrist_loop)

    # Target columns are pelvis, chest yaw, racket shaft and face normal.
    swing = [
        (-PRE_STEP,(-2.87,.822,-4.40),-.12, (.17,.70,.70), (.46,-.64,.63)),
        (-45,(-2.91,.790,-4.41),-.23, (.06,.64,.76), (.62,-.61,.50)),
        (-26,(-2.85,.828,-4.53),-.61, (.15,.88,.44), (.56,-.21,.80)),
        (0,(-2.75,.809,-4.60),-.98, (.14,.96,-.24), (.52,.11,.84)),
        (26,(-2.70,.843,-4.55),-1.10, (-.02,.92,-.38),(.60,.05,.80)),
        (48,(-2.68,.806,-4.53),-1.16, (-.26,.55,-.84),(.46,.45,.79)),
        (66,(-2.67,.762,-4.53),-1.10,(-.33,-.70,-.64),(.35,.76,-.38)),
        (84,(-2.66,.752,-4.51),-.98,(-.38,-.72,-.58),(.45,.80,-.33)),
        (103,(-2.63,.876,-4.46),-.66,(-.58,.65,-.48),(.26,.64,.71)),
        (114,(-2.60,1.007,-4.42),-.40,(-.38,.90,.10),(.24,.02,.97)),
        (125,(-2.56,1.057,-4.39),-.13,(.09,.985,.15),(.28,-.02,.96)),
        (132,(-2.54,1.037,-4.34),.08,(.37,.91,.20),(.44,.07,.87)),
        (143,(-2.53,.929,-4.27),.29,(.58,.75,.32),(.62,-.09,.77)),
        (158,(-2.57,.773,-4.17),.47,(.76,.38,.53),(.49,-.08,.87)),
        (178,(-2.52,.823,-4.12),.59,(.54,.24,.81),(.47,-.86,-.11)),
        (202,(-2.48,.802,-4.09),.53,(.20,-.26,.94),(.62,-.75,-.33)),
        (238,(-2.52,.856,-4.07),.21,(.12,.22,.97),(.28,-.94,.18)),
        (280,(-2.54,.842,-4.08),.09,(.17,.48,.86),(.26,-.86,.42)),
        (328,(-2.55,.849,-4.08),.054,(.17,.53,.83),(.25,-.84,.46)),
    ]
    swing = [(f,v(hip),yaw,v(axis),v(normal)) for f,hip,yaw,axis,normal in swing]
    racket_rotation = rotation_curve(swing)
    # Upper and lower directions in court space. Their plane defines the elbow hinge.
    arm_keys = [(frame,v(upper),v(lower)) for frame,upper,lower in [
        (-PRE_STEP,(.54,-.82,.22),(-.33,.55,.77)),
        (-45,(.57,-.80,.21),(-.32,.56,.78)),
        (-26,(.66,-.70,-.26),(-.22,.64,.72)),
        (0,(.72,-.18,-.67),(-.16,.94,.29)),
        (26,(.69,.06,-.72),(-.22,.94,-.19)),
        (48,(.80,.18,-.56),(-.34,.77,-.56)),
        (66,(.91,.34,-.25),(-.50,.34,-.80)),
        (84,(.85,.45,-.28),(-.53,.39,-.76)),
        (103,(.59,.76,-.10),(-.64,.70,-.34)),
        (114,(.45,.81,-.25),(-.69,.79,.07)),
        (125,(.26,.88,.03),(-.46,.90,.11)),
        (132,(.27,.81,.28),(-.31,.88,.29)),
        (143,(.58,.67,.47),(-.15,.74,.66)),
        (158,(.86,.37,.35),(.02,.61,.79)),
        (178,(.89,-.21,.40),(.10,.30,.95)),
        (202,(.56,-.75,.34),(-.27,-.40,.88)),
        (238,(.55,-.77,.31),(-.35,-.24,.90)),
        (328,(.58,-.75,.31),(-.35,-.22,.91)),
    ]]
    # Point with the off arm, then fold it down and in as the racket comes up.
    free = [(f,v(upper),v(lower)) for f,upper,lower in [
        (-PRE_STEP,(-.31,-.88,.36),(.46,.36,.82)),
        (-40,(-.30,-.80,.51),(.46,.40,.80)),
        (-18,(-.28,-.35,.90),(.38,.56,.74)),
        (0,(-.34,.06,.94),(.13,.60,.79)),
        (32,(-.30,.52,.80),(.06,.80,.54)),
        (65,(-.27,.79,.54),(.03,.93,.32)),
        (87,(-.25,.84,.48),(.04,.95,.29)),
        (103,(-.32,.56,.76),(.16,.88,.45)),
        (115,(-.47,-.04,.89),(.53,.48,.70)),
        (125,(-.42,-.57,.71),(.77,.08,.61)),
        (145,(-.32,-.90,.32),(.72,.19,.68)),
        (169,(-.60,-.77,.18),(.37,.02,.93)),
        (202,(-.61,-.77,.16),(.23,-.48,.85)),
        (243,(-.43,-.86,.28),(.42,-.16,.89)),
        (328,(-.31,-.89,.32),(.55,.14,.82)),
    ]]

    # Fixed plants with separate flight intervals. Ease the shoe between plants
    # only while lifted. The rear leg trails the pelvis through the jump.
    def footstep(side, frame):
        plants = {
            'R': [(-43,-14,(-2.60,-4.49,.09),(-2.54,-4.80,.68),.101),
                  (97,184,(-2.54,-4.80,.68),(-2.26,-4.12,.24),.245)],
            'L': [(-9,33,(-3.14,-4.38,-.16),(-2.87,-4.19,.15),.107),
                  (105,147,(-2.87,-4.19,.15),(-2.81,-4.02,-.12),.153)],
        }
        for start,end,a,b,lift in plants[side]:
            if frame <= end:
                break
        t = max(0,min(1,(frame-start)/(end-start)))
        arc = math.sin(math.pi*t)**2
        x,z,heading = Vector(a).lerp(Vector(b),smooth(.12,.88,t))
        pitch = .22*arc
        if side == 'R' and start == 97:
            z -= .18*math.sin(math.pi*smooth(.0,.91,t))**2
            pitch = .63*arc
        return v((x,.120+lift*arc,z)), Quaternion(up,heading) @ Quaternion(local_x,pitch)

    poses, prior, world_rotation = {}, {}, {}
    up = v((0,1,0))
    local_x = Vector((1,0,0))
    local_y = Vector((0,1,0))

    def relative(name, local_rotation=None):
        b = bones[name].bone
        pose = poses[b.parent.name] @ b.parent.matrix_local.inverted() @ b.matrix_local
        if local_rotation is not None:
            pose @= local_rotation
        poses[name] = pose

    def aim(name, start, end, guide):
        b = bones[name].bone
        rest = guide.to_quaternion() @ b.matrix_local.to_quaternion()
        along = (end - start).normalized()
        previous = world_rotation.get(name, rest)
        # Transport the prior orientation with the bone's small frame-to-frame swing.
        # A fresh rest-axis alignment can roll 180 degrees at an antiparallel pose.
        rot = (previous @ local_y).rotation_difference(along) @ previous
        reference = rest @ local_x
        target = reference - along*reference.dot(along)
        if target.length > .0001:
            turn = math.atan2(along.dot((rot@local_x).cross(target)), (rot@local_x).dot(target))
            limit = math.radians(4) * smooth(.07,.62,target.length)
            turn = max(-limit,min(limit,turn))
            rot = Quaternion(along, turn) @ rot
        world_rotation[name] = rot
        poses[name] = matrix(start, rot)

    def rest_offset(name, parent):
        return poses[parent] @ (bones[parent].bone.matrix_local.inverted() @ bones[name].bone.head_local)

    # World-space angles about the court axes. Bone local Y runs along the
    # spine, so multiplying it by a world yaw directly would tip the torso.
    # Columns: pelvis turn, forward lean, shoulder tilt, head yaw and elevation.
    posture = [
        (-PRE_STEP,-.08,.22,-.02,.28,.05),(-45,-.14,.24,-.03,.28,.10),
        (-26,-.43,.17,-.07,.26,.17),(0,-.70,.07,-.12,.23,.22),
        (33,-.74,.01,-.19,.21,.35),(65,-.71,-.09,-.26,.15,.57),
        (83,-.55,-.16,-.28,.13,.75),(103,-.24,-.19,-.15,.12,.91),
        (114,-.09,-.12,.01,.15,.94),(125,.07,-.04,.15,.22,.85),
        (143,.29,.12,.19,.30,.39),(161,.42,.29,.09,.33,.13),
        (186,.46,.23,.02,.32,-.02),(202,.38,.22,-.03,.34,-.10),
        (239,.19,.16,-.05,.41,-.03),(279,.10,.18,-.03,.51,.07),
        (328,.08,.15,-.02,.62,.13),
    ]
    previous_roll = (None,None)
    for clip_frame in range(scene.frame_start,scene.frame_end+1):
        frame = clip_frame-PRE_STEP
        hip, yaw = [keycurve(swing,frame,i) for i in (1,2)]
        pelvis_turn,lean,tilt,look,lift = [keycurve(posture,frame,i) for i in range(1,6)]
        pelvis_yaw = Quaternion(up,-pelvis_turn)
        chest = Quaternion(v((0,0,1)), tilt) @ Quaternion(local_x,lean) @ Quaternion(up,-yaw)
        head = Quaternion(up,look) @ Quaternion(local_x,-lift)
        for part,rotation in [('Pelvis',pelvis_yaw),('Spine',pelvis_yaw.slerp(chest,.55)),
                              ('Chest',chest),('Neck',chest.slerp(head,.45)),('Head',head)]:
            bone = bones[part].bone
            origin = rest_offset(part,bone.parent.name) if bone.parent else hip
            poses[part] = matrix(origin,rotation @ bone.matrix_local.to_quaternion())
        chest_guide = poses['Chest'] @ bones['Chest'].bone.matrix_local.inverted()
        rq = racket_rotation(frame)

        for side, sign in [('R',1),('L',-1)]:
            postfix = '.'+side
            name = lambda part: part+postfix
            relative(name("Clavicle"))
            shoulder = rest_offset(name("Upper arm"),name("Clavicle"))
            collar = poses[name('Clavicle')].translation
            if side == 'R':
                raise_arm = smooth(35,119,frame)*(1-smooth(139,194,frame))
            else:
                raise_arm = smooth(-10,54,frame)*(1-smooth(93,126,frame))
            shoulder += up*(.052*raise_arm)
            shoulder = collar + (shoulder-collar).normalized()*bones[name('Clavicle')].bone.length
            aim(name("Clavicle"), collar, shoulder, chest_guide)
            if side == 'R':
                upper,lower = [keycurve(arm_keys,frame,i) for i in (1,2)]
                requested_hand = rq @ rest_rotation @ bones["Hand.R"].bone.matrix_local.to_quaternion()
                previous_roll = hitting_arm(bones,poses,shoulder,upper,lower,requested_hand,
                                           chest_guide.to_quaternion(),previous_roll)
            else:
                upper,lower = [keycurve(free,frame,i).normalized() for i in (1,2)]
                upper_bone,lower_bone = [bones[name(part)].bone for part in ('Upper arm','Forearm')]
                elbow = shoulder+upper*upper_bone.length
                wrist = elbow+lower*lower_bone.length
                rest = (upper_bone.tail_local-upper_bone.head_local).normalized()
                rotation = (chest @ rest).rotation_difference(upper) @ chest
                poses[name('Shoulder skin')] = matrix(shoulder,chest.slerp(rotation,.5)
                                                        @ upper_bone.matrix_local.to_quaternion())
                poses[name('Upper arm')] = matrix(shoulder,rotation @ upper_bone.matrix_local.to_quaternion())
                rest = (lower_bone.tail_local-lower_bone.head_local).normalized()
                rotation = (rotation @ rest).rotation_difference(lower) @ rotation
                poses[name('Forearm')] = matrix(elbow,rotation @ lower_bone.matrix_local.to_quaternion())
                relative(name("Forearm twist"))
                relative(name("Hand"),Matrix.Rotation(-.045,4,'X'))
                for digit in [*fingers, 'Thumb']:
                    for i in (1,2):
                        relative(name(f"{digit}.{i:02}"))

            upper = rest_offset(name("Thigh"),"Pelvis")
            ankle, foot_rot = footstep(side,frame)
            leg_turn = -pelvis_turn*.68+sign*.25
            guide = Matrix.Rotation(leg_turn,4,up)
            knee, ankle = aim_ik(upper,ankle,guide @ v((0,0,1)),
                                 bones[name("Thigh")].bone.length,bones[name("Shin")].bone.length)
            aim(name("Thigh"),upper,knee,guide)
            aim(name("Shin"),knee,ankle,guide)
            poses[name("Foot")] = matrix(ankle,foot_rot @ bones[name("Foot")].bone.matrix_local.to_quaternion())
            relative(name("Toe"))

        for b in bones:
            parent_args = {}
            if b.parent:
                parent_args = {'parent_matrix': poses[b.parent.name], 'parent_matrix_local': b.parent.bone.matrix_local}
            local = b.bone.convert_local_to_pose(poses[b.name], b.bone.matrix_local, invert=True, **parent_args)
            translation, rotation, _ = local.decompose()
            if b.name in prior:
                rotation.make_compatible(prior[b.name])
            prior[b.name] = rotation.copy()
            b.rotation_mode = 'QUATERNION'
            b.location = translation
            b.rotation_quaternion = rotation
            b.keyframe_insert('location', frame=clip_frame, group=b.name)
            b.keyframe_insert('rotation_quaternion', frame=clip_frame, group=b.name)

    action = rig.animation_data.action
    action.name = "Kick smash"
    for channelbag in action.layers[0].strips[0].channelbags:
        for fcurve in channelbag.fcurves:
            for key in fcurve.keyframe_points:
                key.interpolation = 'LINEAR'
    scene.frame_set(CONTACT)
    bpy.ops.object.select_all(action='DESELECT')
    body.select_set(True)
    bpy.context.view_layer.objects.active = body
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == 'VIEW_3D':
                space = area.spaces.active
                space.shading.type = 'MATERIAL'
                space.region_3d.view_location = v((-2.54,1.40,-4.33))
                space.region_3d.view_distance = 3.8
                direction = v((.49,.17,-1))
                space.region_3d.view_rotation = direction.to_track_quat('Z','Y')
    bpy.ops.file.pack_all()
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(ROOT/"assets/Padel-Kick-Smash.blend"))
    bpy.ops.export_scene.gltf(
        filepath=str(ROOT/"dist/kick-smash.glb"), export_format='GLB', export_extras=True,
        export_animations=True, export_animation_mode='ACTIONS', export_force_sampling=True,
        export_frame_range=True, export_current_frame=False, export_optimize_animation_size=True,
    )


if __name__ == '__main__':
    main()
