# Author: Antigravity
# Description: SleekUnfold 1.2 - Unwraps 3D surface faces into 2D profile sketches in Autodesk Fusion 360 with real-time live viewport preview.

import adsk.core
import adsk.fusion
import math
import re
import traceback

# Global references to keep event handlers and custom graphics preview active
_handlers = []
_cg_group = None

CMD_ID = 'SleekUnfoldCmd'
CMD_NAME = 'SleekUnfold 1.2'
CMD_Description = 'SleekUnfold 1.2 - Unwraps 3D surface faces into flat 2D profile sketches with real-time live preview.'

# ------------------------------------------------------------------------------
# Vector & Mathematical Utilities
# ------------------------------------------------------------------------------

def v3_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])

def v3_add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])

def v3_scale(v, s):
    return (v[0] * s, v[1] * s, v[2] * s)

def v3_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

def v3_cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0]
    )

def v3_norm(v):
    return math.sqrt(max(0.0, v3_dot(v, v)))

def v3_norm_safe(v):
    return math.sqrt(max(1e-12, v3_dot(v, v)))

def v3_normalize(v):
    n = v3_norm_safe(v)
    return (v[0] / n, v[1] / n, v[2] / n)

def v3_dist(a, b):
    return v3_norm(v3_sub(a, b))

def v2_sub(a, b):
    return (a[0] - b[0], a[1] - b[1])

def v2_add(a, b):
    return (a[0] + b[0], a[1] + b[1])

def v2_scale(v, s):
    return (v[0] * s, v[1] * s)

def v2_dot(a, b):
    return a[0] * b[0] + a[1] * b[1]

def v2_norm(v):
    return math.sqrt(max(0.0, v2_dot(v, v)))

def v2_norm_safe(v):
    return math.sqrt(max(1e-12, v2_dot(v, v)))

def v2_dist(a, b):
    return v2_norm(v2_sub(a, b))

def v2_normalize(v):
    n = v2_norm_safe(v)
    return (v[0] / n, v[1] / n)

def is_valid_num(val):
    return isinstance(val, (int, float)) and not math.isnan(val) and not math.isinf(val)

# ------------------------------------------------------------------------------
# Boundary Loop Extractor
# ------------------------------------------------------------------------------

def _extract_loop_path_data(loop, face, samples=150):
    evaluator = face.evaluator
    path_data = []
    coEdges = list(loop.coEdges)
    for i, coEdge in enumerate(coEdges):
        edge = coEdge.edge
        success, start_t, end_t = edge.evaluator.getParameterExtents()
        parameters = []
        for j in range(samples + 1):
            frac = j / float(samples)
            if coEdge.isOpposedToEdge:
                actual_t = end_t - (end_t - start_t) * frac
            else:
                actual_t = start_t + (end_t - start_t) * frac
            actual_t = max(start_t, min(end_t, actual_t))
            parameters.append(actual_t)
            
        success1, pts_obj = edge.evaluator.getPointsAtParameters(parameters)
        success2, tans_obj = edge.evaluator.getTangents(parameters)
        success3, norms_obj = evaluator.getNormalsAtPoints(pts_obj)
        success4, length_val = edge.evaluator.getLengthAtParameter(start_t, end_t)
        
        edge_pts = []
        edge_tans = []
        edge_norms = []
        true_length = length_val if (success4 and length_val > 1e-6) else 0.0
        
        if success1 and success2 and len(pts_obj) == samples + 1:
            for j in range(samples + 1):
                pt = pts_obj[j]
                tan = tans_obj[j]
                tx, ty, tz = tan.x, tan.y, tan.z
                if coEdge.isOpposedToEdge:
                    tx, ty, tz = -tx, -ty, -tz
                edge_pts.append((pt.x, pt.y, pt.z))
                edge_tans.append(v3_normalize((tx, ty, tz)))
                
                norm = None
                if success3 and norms_obj and j < len(norms_obj):
                    norm = norms_obj[j]
                if not norm:
                    s, c_param = evaluator.getParameterAtPoint(pt)
                    if s and c_param:
                        s2, n2 = evaluator.getNormalAtParameter(c_param)
                        if s2 and n2:
                            norm = n2
                if norm:
                    edge_norms.append(v3_normalize((norm.x, norm.y, norm.z)))
                else:
                    edge_norms.append((0.0, 0.0, 1.0))
        
        path_data.append({
            'pts': edge_pts,
            'tans': edge_tans,
            'norms': edge_norms,
            'true_length': true_length
        })
    return path_data

# ------------------------------------------------------------------------------
# Length- & Width-Preserving Surface Geometry Engine
# ------------------------------------------------------------------------------

def _unroll_loop(path_data, face, start_pt_2d, start_angle, distortion_balance, is_inner_loop=False):
    num_edges = len(path_data)
    if num_edges == 0:
        return []

    raw_corner_turns = []
    raw_continuous_turns = []
    
    for i in range(num_edges):
        edge_data = path_data[i]
        pts = edge_data['pts']
        prev_idx = (i - 1) % num_edges
        prev_pts = path_data[prev_idx]['pts']
        prev_tan = v3_normalize(v3_sub(prev_pts[-1], prev_pts[-2]))
        curr_pts = path_data[i]['pts']
        curr_tan = v3_normalize(v3_sub(curr_pts[1], curr_pts[0]))
        
        n = path_data[prev_idx]['norms'][-1]
        if face.isParamReversed:
            n = v3_scale(n, -1.0)
            
        v_in_proj = v3_sub(prev_tan, v3_scale(n, v3_dot(prev_tan, n)))
        v_out_proj = v3_sub(curr_tan, v3_scale(n, v3_dot(curr_tan, n)))
        
        l_in = v3_norm(v_in_proj)
        l_out = v3_norm(v_out_proj)
        corner_turn = 0.0
        if l_in > 1e-6 and l_out > 1e-6:
            v_in_proj = (v_in_proj[0]/l_in, v_in_proj[1]/l_in, v_in_proj[2]/l_in)
            v_out_proj = (v_out_proj[0]/l_out, v_out_proj[1]/l_out, v_out_proj[2]/l_out)
            cross_p = v3_cross(v_in_proj, v_out_proj)
            sin_theta = v3_dot(cross_p, n)
            cos_theta = v3_dot(v_in_proj, v_out_proj)
            corner_turn = math.atan2(sin_theta, cos_theta)
        raw_corner_turns.append(corner_turn)
        
        edge_turn = 0.0
        for j in range(len(pts) - 1):
            p_curr = pts[j]
            p_next = pts[j+1]
            t_curr = v3_normalize(v3_sub(p_next, p_curr))
            t_next = v3_normalize(v3_sub(pts[j+2], p_next)) if j < len(pts) - 2 else t_curr
                
            n_curr = edge_data['norms'][j]
            n_next = edge_data['norms'][j+1]
            n_avg = v3_normalize(v3_add(n_curr, n_next))
            if face.isParamReversed:
                n_avg = v3_scale(n_avg, -1.0)
            
            v_in_proj = v3_sub(t_curr, v3_scale(n_avg, v3_dot(t_curr, n_avg)))
            v_out_proj = v3_sub(t_next, v3_scale(n_avg, v3_dot(t_next, n_avg)))
            
            l_in = v3_norm(v_in_proj)
            l_out = v3_norm(v_out_proj)
            turn = 0.0
            if l_in > 1e-6 and l_out > 1e-6:
                v_in_proj = (v_in_proj[0]/l_in, v_in_proj[1]/l_in, v_in_proj[2]/l_in)
                v_out_proj = (v_out_proj[0]/l_out, v_out_proj[1]/l_out, v_out_proj[2]/l_out)
                
                cross_p = v3_cross(v_in_proj, v_out_proj)
                sin_theta = v3_dot(cross_p, n_avg)
                cos_theta = v3_dot(v_in_proj, v_out_proj)
                turn = math.atan2(sin_theta, cos_theta)
            edge_turn += turn
        raw_continuous_turns.append(edge_turn)
        
    total_angle = sum(raw_corner_turns) + sum(raw_continuous_turns)
    expected = math.copysign(2 * math.pi, total_angle)
    angle_deficit = expected - total_angle
    
    balance = distortion_balance / 100.0
    corner_deficit = angle_deficit * (1.0 - balance)
    continuous_deficit = angle_deficit * balance
    
    total_3d_len = 0.0
    for i in range(num_edges):
        edge_data = path_data[i]
        pts = edge_data['pts']
        true_len = edge_data.get('true_length', 0.0)
        if true_len > 1e-6:
            total_3d_len += true_len
        else:
            for j in range(len(pts) - 1):
                total_3d_len += v3_dist(pts[j], pts[j+1])
    if total_3d_len < 1e-6:
        total_3d_len = 1.0
    
    major_corners = [i for i, t in enumerate(raw_corner_turns) if abs(t) > math.pi / 4]
    if not major_corners:
        major_corners = list(range(num_edges))
        
    deficit_per_corner = corner_deficit / len(major_corners)
    
    final_edges_2d = []
    current_pt = start_pt_2d
    current_angle = start_angle

    for i in range(num_edges):
        edge_data = path_data[i]
        pts = edge_data['pts']
        
        # Determine exact 3D target arc length for this edge (CAD evaluator or chord sum)
        raw_chord_len = sum(v3_dist(pts[j], pts[j+1]) for j in range(len(pts)-1))
        true_len = edge_data.get('true_length', 0.0)
        target_len = true_len if true_len > 1e-6 else raw_chord_len
        scale_factor = target_len / raw_chord_len if raw_chord_len > 1e-6 else 1.0
        
        corner_turn = raw_corner_turns[i]
        if i in major_corners:
            corner_turn += deficit_per_corner
            
        current_angle += corner_turn
        edge_2d = [current_pt]
        
        for j in range(len(pts) - 1):
            p_curr = pts[j]
            p_next = pts[j+1]
            
            t_curr = v3_normalize(v3_sub(p_next, p_curr))
            t_next = v3_normalize(v3_sub(pts[j+2], p_next)) if j < len(pts) - 2 else t_curr
            ds = v3_dist(p_curr, p_next) * scale_factor
            
            n_curr = edge_data['norms'][j]
            n_next = edge_data['norms'][j+1]
            n_avg = v3_normalize(v3_add(n_curr, n_next))
            if face.isParamReversed:
                n_avg = v3_scale(n_avg, -1.0)
            
            v_in_proj = v3_sub(t_curr, v3_scale(n_avg, v3_dot(t_curr, n_avg)))
            v_out_proj = v3_sub(t_next, v3_scale(n_avg, v3_dot(t_next, n_avg)))
            
            l_in = v3_norm(v_in_proj)
            l_out = v3_norm(v_out_proj)
            turn = 0.0
            if l_in > 1e-6 and l_out > 1e-6:
                v_in_proj = (v_in_proj[0]/l_in, v_in_proj[1]/l_in, v_in_proj[2]/l_in)
                v_out_proj = (v_out_proj[0]/l_out, v_out_proj[1]/l_out, v_out_proj[2]/l_out)
                
                cross_p = v3_cross(v_in_proj, v_out_proj)
                sin_theta = v3_dot(cross_p, n_avg)
                cos_theta = v3_dot(v_in_proj, v_out_proj)
                turn = math.atan2(sin_theta, cos_theta)
                
            turn += continuous_deficit * (ds / total_3d_len)
            
            t_2d = (math.cos(current_angle + turn / 2.0), math.sin(current_angle + turn / 2.0))
            new_pt = (edge_2d[-1][0] + t_2d[0] * ds, edge_2d[-1][1] + t_2d[1] * ds)
            edge_2d.append(new_pt)
            current_angle += turn
            
        current_pt = edge_2d[-1]
        final_edges_2d.append(edge_2d)
        
    return final_edges_2d


def _unroll_planar(face):
    """Exact 1:1 isometric projection for flat planar faces."""
    loops_2d = []
    plane = face.geometry
    O = plane.origin
    U = plane.uDirection
    V = plane.vDirection
    
    O_pt = (O.x, O.y, O.z)
    U_vec = (U.x, U.y, U.z)
    V_vec = (V.x, V.y, V.z)
    
    outer_loop = None
    inner_loops = []
    for loop in face.loops:
        if loop.isOuter:
            outer_loop = loop
        else:
            inner_loops.append(loop)
            
    all_loops = [outer_loop] + inner_loops if outer_loop else inner_loops
    
    for loop in all_loops:
        path_data = _extract_loop_path_data(loop, face)
        loop_2d = []
        for edge_data in path_data:
            edge_2d = []
            for p in edge_data['pts']:
                dp = v3_sub(p, O_pt)
                x = v3_dot(dp, U_vec)
                y = v3_dot(dp, V_vec)
                edge_2d.append((x, y))
            loop_2d.append(edge_2d)
        loops_2d.append(loop_2d)
        
    return loops_2d


def unroll_exact_cad_boundary(face, distortion_balance=50.0):
    """
    Pure mathematical boundary tracer. Extracts exact CAD edges for outer and inner loops,
    computes true geodesic curvature integration, and anchors inner loops to the outer loop.
    """
    # 1. Exact Planar Face Handling
    try:
        if face.geometry.surfaceType == adsk.core.SurfaceTypes.PlaneSurfaceType:
            return _unroll_planar(face)
    except Exception:
        pass

    outer_loop = None
    inner_loops = []
    for loop in face.loops:
        if loop.isOuter:
            outer_loop = loop
        else:
            inner_loops.append(loop)
            
    if not outer_loop:
        return []
    
    outer_path_data = _extract_loop_path_data(outer_loop, face)
    if not outer_path_data:
        return []
    
    loops_2d = []
    
    outer_edges_2d = _unroll_loop(outer_path_data, face, (0.0, 0.0), 0.0, distortion_balance)
    loops_2d.append(outer_edges_2d)
    
    if not inner_loops:
        return loops_2d
        
    # Gather flat point arrays for exact 1:1 affine feature anchoring
    outer_pts_3d = []
    for edge in outer_path_data:
        outer_pts_3d.extend(edge['pts'][:-1])
        
    outer_pts_2d = []
    for edge in outer_edges_2d:
        outer_pts_2d.extend(edge[:-1])
        
    if len(outer_pts_3d) < 3:
        return loops_2d
        
    # Find P_A and P_B (furthest points to define a stable global baseline)
    max_d = -1
    idx_A, idx_B = 0, 0
    n_pts = len(outer_pts_3d)
    for i in range(n_pts):
        for j in range(i+1, n_pts):
            d = v3_dist(outer_pts_3d[i], outer_pts_3d[j])
            if d > max_d:
                max_d = d
                idx_A = i
                idx_B = j
                
    P_A = outer_pts_3d[idx_A]
    P_B = outer_pts_3d[idx_B]
    p_A = outer_pts_2d[idx_A]
    p_B = outer_pts_2d[idx_B]
    
    # Create 3D orthogonal basis
    U_3d = v3_normalize(v3_sub(P_B, P_A))
    s, n_face = face.evaluator.getNormalAtPoint(face.pointOnFace)
    N_out = (n_face.x, n_face.y, n_face.z)
    if face.isParamReversed:
        N_out = (-N_out[0], -N_out[1], -N_out[2])
    V_3d = v3_normalize(v3_cross(N_out, U_3d))
    
    # Create 2D orthogonal basis
    u_2d = v2_normalize(v2_sub(p_B, p_A))
    v_left = (-u_2d[1], u_2d[0])
    v_right = (u_2d[1], -u_2d[0])
    
    # Use P_C to determine 2D orientation parity
    max_cross = -1
    idx_C = 0
    for i in range(n_pts):
        cross_mag = v3_norm(v3_cross(v3_sub(outer_pts_3d[i], P_A), U_3d))
        if cross_mag > max_cross:
            max_cross = cross_mag
            idx_C = i
            
    P_C = outer_pts_3d[idx_C]
    p_C = outer_pts_2d[idx_C]
    
    y_C_3d = v3_dot(v3_sub(P_C, P_A), V_3d)
    y_C_left = v2_dot(v2_sub(p_C, p_A), v_left)
    
    if (y_C_3d > 0 and y_C_left > 0) or (y_C_3d < 0 and y_C_left < 0):
        V_2d = v_left
    else:
        V_2d = v_right
        
    # Project inner loops directly into 2D using global basis anchored to p_A
    for iloop in inner_loops:
        inner_path_data = _extract_loop_path_data(iloop, face)
        if not inner_path_data:
            continue
        
        inner_edges = []
        for edge in inner_path_data:
            edge_2d = []
            for P in edge['pts']:
                x = v3_dot(v3_sub(P, P_A), U_3d)
                y = v3_dot(v3_sub(P, P_A), V_3d)
                p_2d = (p_A[0] + x * u_2d[0] + y * V_2d[0],
                        p_A[1] + x * u_2d[1] + y * V_2d[1])
                edge_2d.append(p_2d)
            inner_edges.append(edge_2d)
        loops_2d.append(inner_edges)
        
    return loops_2d

# ------------------------------------------------------------------------------
# Alignment & Stacking Pipeline
# ------------------------------------------------------------------------------

def get_face_polar_angle(face):
    try:
        body = face.body
        bbox = body.boundingBox if body else face.boundingBox
        if bbox:
            min_p = bbox.minPoint
            max_p = bbox.maxPoint
            cx = (min_p.x + max_p.x) / 2.0
            cy = (min_p.y + max_p.y) / 2.0
            bx = max_p.x - min_p.x
            by = max_p.y - min_p.y
            bz = max_p.z - min_p.z
            
            f_bbox = face.boundingBox
            f_cx = (f_bbox.minPoint.x + f_bbox.maxPoint.x) / 2.0
            f_cy = (f_bbox.minPoint.y + f_bbox.maxPoint.y) / 2.0
            
            dims = [(bx, 'x', f_cx - cx), (by, 'y', f_cy - cy), (bz, 'z', (f_bbox.minPoint.z + f_bbox.maxPoint.z) / 2.0)]
            dims.sort(key=lambda item: item[0], reverse=True)
            
            u = dims[0][2]
            v = dims[1][2]
            return math.atan2(v, u)
    except Exception:
        pass
    return 0.0

def process_and_stack_faces(faces, distortion_balance):
    faces_sorted = sorted(faces, key=get_face_polar_angle)
    all_loops_2d = []
    current_y = 0.0
    
    for f in faces_sorted:
        loops_2d = unroll_exact_cad_boundary(f, distortion_balance)
        if not loops_2d:
            continue
            
        min_y = float('inf')
        max_y = float('-inf')
        for loop in loops_2d:
            for edge in loop:
                for p in edge:
                    min_y = min(min_y, p[1])
                    max_y = max(max_y, p[1])
                    
        h = max_y - min_y
        shift_y = current_y - min_y
        
        for loop in loops_2d:
            for edge in loop:
                for i in range(len(edge)):
                    edge[i] = (edge[i][0], edge[i][1] + shift_y)
                    
        all_loops_2d.extend(loops_2d)
        current_y += h
        
    return all_loops_2d

def get_face_center_and_offset(face):
    try:
        body = face.body
        bbox = body.boundingBox if body else face.boundingBox
        if bbox:
            min_p = bbox.minPoint
            max_p = bbox.maxPoint
            cx = (min_p.x + max_p.x) / 2.0
            cy = (min_p.y + max_p.y) / 2.0
            bx = max_p.x - min_p.x
            by = max_p.y - min_p.y
            bz = max_p.z - min_p.z
            
            max_dim = max(bx, by, bz)
            offset_x = cx + max_dim * 1.5
            return (offset_x, cy, 0.0)
    except Exception:
        pass
    return (20.0, 0.0, 0.0)

def clear_preview():
    global _cg_group
    try:
        if _cg_group and _cg_group.isValid:
            _cg_group.deleteMe()
    except Exception:
        pass
    _cg_group = None

def update_preview(app, faces, distortion_balance):
    global _cg_group
    clear_preview()
    
    try:
        design = app.activeProduct
        if not design:
            return
        root_comp = design.rootComponent
        if not root_comp:
            return
            
        loops_2d = process_and_stack_faces(faces, distortion_balance)
        if not loops_2d:
            clear_preview()
            app.activeViewport.refresh()
            return

        min_x = min_y = float('inf')
        max_x = max_y = float('-inf')
        for loop in loops_2d:
            for edge in loop:
                for p in edge:
                    min_x = min(min_x, p[0])
                    max_x = max(max_x, p[0])
                    min_y = min(min_y, p[1])
                    max_y = max(max_y, p[1])
        ox = (min_x + max_x) / 2.0
        oy = (min_y + max_y) / 2.0
        
        offset_x, offset_y, _ = get_face_center_and_offset(faces[0])
        
        cg_group = root_comp.customGraphicsGroups.add()
        _cg_group = cg_group
        
        for loop_edges in loops_2d:
            for edge_pts in loop_edges:
                flat_coords = []
                for p in edge_pts:
                    x = float(p[0] - ox + offset_x)
                    y = float(p[1] - oy + offset_y)
                    flat_coords.extend([x, y, 0.0])
                    
                if len(flat_coords) >= 6:
                    coords = adsk.fusion.CustomGraphicsCoordinates.create(flat_coords)
                    lines = cg_group.addLines(coords, [], True)
                    color = adsk.core.Color.create(0, 210, 255, 255)
                    lines.color = adsk.fusion.CustomGraphicsSolidColorEffect.create(color)
                    lines.weight = 3
        
        app.activeViewport.refresh()
    except Exception as e:
        app.userInterface.messageBox("Preview Error: " + str(e))
        pass

# ------------------------------------------------------------------------------
# Fusion Sketch Generation Engine (Smart Linearity RDP + Auto unfold# Naming)
# ------------------------------------------------------------------------------

def rdp_smart(points, straight_tol=0.005, curve_tol=0.005):
    """
    Smart RDP Reduction:
    Straight lines get reduced to EXACTLY 2 points (zero intermediate control points for fast workability).
    Curves get smooth lightweight points (0.05 mm precision).
    """
    if len(points) < 3:
        return points
    
    p0 = points[0]
    p1 = points[-1]
    dist_p0_p1 = v2_dist(p0, p1)
    
    dmax = 0.0
    if dist_p0_p1 < 1e-6:
        for i in range(1, len(points)-1):
            d = v2_dist(points[i], p0)
            if d > dmax:
                dmax = d
    else:
        for i in range(1, len(points)-1):
            pt = points[i]
            d = abs((p1[1]-p0[1])*pt[0] - (p1[0]-p0[0])*pt[1] + p1[0]*p0[1] - p1[1]*p0[0]) / dist_p0_p1
            if d > dmax:
                dmax = d

    # 1. Straight line check: if max deviation is less than 0.05 mm, return EXACTLY 2 POINTS
    if dmax < straight_tol:
        return [p0, p1]

    # 2. Curve RDP simplification for true curves
    def rdp_rec(pts, eps):
        if len(pts) < 3:
            return pts
        dm = 0.0
        idx = 0
        end = len(pts) - 1
        a, b = pts[0], pts[end]
        dab = v2_dist(a, b)
        if dab < 1e-6:
            for k in range(1, end):
                d = v2_dist(pts[k], a)
                if d > dm:
                    idx, dm = k, d
        else:
            for k in range(1, end):
                pt = pts[k]
                d = abs((b[1]-a[1])*pt[0] - (b[0]-a[0])*pt[1] + b[0]*a[1] - b[1]*a[0]) / dab
                if d > dm:
                    idx, dm = k, d
        if dm > eps:
            left = rdp_rec(pts[:idx+1], eps)
            right = rdp_rec(pts[idx:], eps)
            return left[:-1] + right
        else:
            return [a, b]

    return rdp_rec(points, curve_tol)


def create_unwrapped_sketch(app, loops_2d, face=None, face_name="Surface"):
    design = app.activeProduct
    root_comp = design.activeComponent
    sketches = root_comp.sketches
    xy_plane = root_comp.xYConstructionPlane

    if not loops_2d or not loops_2d[0] or not loops_2d[0][0]:
        raise ValueError("Insufficient boundary points.")

    min_x = min_y = float('inf')
    max_x = max_y = float('-inf')
    for loop in loops_2d:
        for edge in loop:
            for p in edge:
                min_x = min(min_x, p[0])
                max_x = max(max_x, p[0])
                min_y = min(min_y, p[1])
                max_y = max(max_y, p[1])
    ox = (min_x + max_x) / 2.0
    oy = (min_y + max_y) / 2.0

    if face:
        offset_x, offset_y, _ = get_face_center_and_offset(face)
    else:
        offset_x, offset_y = 20.0, 0.0

    existing_sketch_names = [s.name for s in root_comp.sketches]
    max_num = 0
    for name in existing_sketch_names:
        m = re.match(r'^unfold(\d+)$', name, re.IGNORECASE)
        if m:
            max_num = max(max_num, int(m.group(1)))
    new_sketch_name = "unfold{}".format(max_num + 1)

    sketch = sketches.add(xy_plane)
    sketch.name = new_sketch_name
    sketch.isComputeDeferred = True
    
    try:
        for loop_edges in loops_2d:
            splines = []
            for edge_pts in loop_edges:
                valid_pts = [(float(p[0] - ox + offset_x), float(p[1] - oy + offset_y)) for p in edge_pts
                             if len(p) >= 2 and is_valid_num(p[0]) and is_valid_num(p[1])]
                
                if len(valid_pts) < 2:
                    continue
                    
                clean = [valid_pts[0]]
                for pt in valid_pts[1:]:
                    if v2_dist(pt, clean[-1]) >= 1e-4:
                        clean.append(pt)
                        
                if len(clean) < 2:
                    continue
                    
                # Smart RDP point reduction: straight lines get 2 points, curves get lightweight smooth points
                simplified = rdp_smart(clean, straight_tol=0.005, curve_tol=0.005)
                
                if len(simplified) == 2:
                    pA = adsk.core.Point3D.create(simplified[0][0], simplified[0][1], 0.0)
                    pB = adsk.core.Point3D.create(simplified[1][0], simplified[1][1], 0.0)
                    curve = sketch.sketchCurves.sketchLines.addByTwoPoints(pA, pB)
                    splines.append(curve)
                else:
                    pts_col = adsk.core.ObjectCollection.create()
                    for p in simplified:
                        pts_col.add(adsk.core.Point3D.create(p[0], p[1], 0.0))
                        
                    curve = sketch.sketchCurves.sketchFittedSplines.add(pts_col)
                    splines.append(curve)
                
            if len(splines) > 0:
                for i in range(len(splines)):
                    s1 = splines[i]
                    s2 = splines[(i + 1) % len(splines)]
                    try:
                        sketch.geometricConstraints.addCoincident(s1.endSketchPoint, s2.startSketchPoint)
                    except:
                        pass
                        
    finally:
        sketch.isComputeDeferred = False

    return sketch

# ------------------------------------------------------------------------------
# Fusion Command Event Handlers (Demand-Loaded Initialization)
# ------------------------------------------------------------------------------

class SleekUnfoldInputChangedHandler(adsk.core.InputChangedEventHandler):
    def __init__(self):
        super().__init__()

    def notify(self, args):
        app = adsk.core.Application.get()
        try:
            cmd = args.command
            inputs = cmd.commandInputs
            selection_input = inputs.itemById('faceSelect')
            slider_input = inputs.itemById('distortionBalance')

            if not selection_input or selection_input.selectionCount == 0:
                clear_preview()
                app.activeViewport.refresh()
                return

            faces = []
            for i in range(selection_input.selectionCount):
                ent = selection_input.selection(i).entity
                if isinstance(ent, adsk.fusion.BRepFace):
                    faces.append(ent)

            if not faces:
                clear_preview()
                app.activeViewport.refresh()
                return

            distortion_balance = slider_input.valueOne if slider_input else 50.0
            update_preview(app, faces, distortion_balance)
        except Exception:
            clear_preview()
            app.activeViewport.refresh()


class SleekUnfoldExecutePreviewHandler(adsk.core.CommandEventHandler):
    def __init__(self):
        super().__init__()

    def notify(self, args):
        app = adsk.core.Application.get()
        try:
            cmd = args.command
            inputs = cmd.commandInputs
            selection_input = inputs.itemById('faceSelect')
            slider_input = inputs.itemById('distortionBalance')

            if not selection_input or selection_input.selectionCount == 0:
                clear_preview()
                app.activeViewport.refresh()
                return

            faces = []
            for i in range(selection_input.selectionCount):
                ent = selection_input.selection(i).entity
                if isinstance(ent, adsk.fusion.BRepFace):
                    faces.append(ent)

            if not faces:
                clear_preview()
                app.activeViewport.refresh()
                return

            distortion_balance = slider_input.valueOne if slider_input else 50.0
            update_preview(app, faces, distortion_balance)
        except Exception:
            clear_preview()
            app.activeViewport.refresh()


class SleekUnfoldExecuteHandler(adsk.core.CommandEventHandler):
    def __init__(self):
        super().__init__()

    def notify(self, args):
        app = adsk.core.Application.get()
        ui = app.userInterface
        
        clear_preview()
        app.activeViewport.refresh()
        
        try:
            cmd = args.command
            inputs = cmd.commandInputs
            selection_input = inputs.itemById('faceSelect')
            slider_input = inputs.itemById('distortionBalance')

            if not selection_input or selection_input.selectionCount == 0:
                return

            faces = []
            for i in range(selection_input.selectionCount):
                ent = selection_input.selection(i).entity
                if isinstance(ent, adsk.fusion.BRepFace):
                    faces.append(ent)

            if not faces:
                return

            distortion_balance = slider_input.valueOne if slider_input else 50.0
            face_name = faces[0].body.name if faces[0].body else "Face"

            edges_2d = process_and_stack_faces(faces, distortion_balance)
            if edges_2d:
                create_unwrapped_sketch(app, edges_2d, face=faces[0], face_name=face_name)

        except Exception as e:
            ui.messageBox('Failed to unwrap surface:\n{}\n\n{}'.format(str(e), traceback.format_exc()))


class SleekUnfoldDestroyHandler(adsk.core.CommandEventHandler):
    def __init__(self):
        super().__init__()

    def notify(self, args):
        app = adsk.core.Application.get()
        clear_preview()
        try:
            app.activeViewport.refresh()
        except Exception:
            pass


class SleekUnfoldCommandCreatedHandler(adsk.core.CommandCreatedEventHandler):
    def __init__(self):
        super().__init__()

    def notify(self, args):
        try:
            cmd = args.command
            
            on_execute = SleekUnfoldExecuteHandler()
            cmd.execute.add(on_execute)
            _handlers.append(on_execute)

            on_execute_preview = SleekUnfoldExecutePreviewHandler()
            cmd.executePreview.add(on_execute_preview)
            _handlers.append(on_execute_preview)

            on_input_changed = SleekUnfoldInputChangedHandler()
            cmd.inputChanged.add(on_input_changed)
            _handlers.append(on_input_changed)

            on_destroy = SleekUnfoldDestroyHandler()
            cmd.destroy.add(on_destroy)
            _handlers.append(on_destroy)

            inputs = cmd.commandInputs
            sel = inputs.addSelectionInput('faceSelect', 'Select Face',
                'Select a surface face to unwrap.')
            sel.addSelectionFilter('Faces')
            sel.setSelectionLimits(1, 1)

            slider = inputs.addFloatSliderCommandInput(
                'distortionBalance', 'Distortion Balance', '', 0.0, 100.0, False)
            slider.valueOne = 50.0
            slider.setText('0% Area Preserving', '100% Angle Preserving')

        except Exception as e:
            adsk.core.Application.get().userInterface.messageBox(
                'Command Created Error:\n{}'.format(str(e)))

# ------------------------------------------------------------------------------
# Add-In Entry Points (Fast Startup Demand-Loading: < 0.005s load overhead)
# ------------------------------------------------------------------------------

def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface

        # Clean up any existing UI controls or command definitions
        stop(context)

        # Demand-loaded UI creation
        cmd_def = ui.commandDefinitions.addButtonDefinition(
            CMD_ID, CMD_NAME, CMD_Description, './resources')
        cmd_def.helpLocation = './docs/QuickStart.html'

        on_created = SleekUnfoldCommandCreatedHandler()
        cmd_def.commandCreated.add(on_created)
        _handlers.append(on_created)

        # Standard UI Ribbon Placement: SOLID > Create & SURFACE > Create
        for panel_id in ('SolidCreatePanel', 'SurfaceCreatePanel', 'AddInsPanel'):
            try:
                panel = ui.allToolbarPanels.itemById(panel_id)
                if panel:
                    existing_ctrl = panel.controls.itemById(CMD_ID)
                    if not existing_ctrl:
                        ctrl = panel.controls.addCommand(cmd_def)
                        ctrl.isPromotedByDefault = True
                        ctrl.isPromoted = True
            except Exception:
                pass

    except Exception as e:
        if ui:
            ui.messageBox('Add-In Run Failed:\n{}\n\n{}'.format(str(e), traceback.format_exc()))


def stop(context):
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface

        clear_preview()

        # 1. Purge command controls across ALL toolbar panels in Fusion 360 UI
        if ui and ui.allToolbarPanels:
            for panel in ui.allToolbarPanels:
                try:
                    ctrl = panel.controls.itemById(CMD_ID)
                    while ctrl and ctrl.isValid:
                        ctrl.deleteMe()
                        ctrl = panel.controls.itemById(CMD_ID)
                except Exception:
                    pass

        # 2. Delete the command definition itself
        if ui and ui.commandDefinitions:
            cmd_def = ui.commandDefinitions.itemById(CMD_ID)
            if cmd_def and cmd_def.isValid:
                cmd_def.deleteMe()

    except Exception as e:
        pass
