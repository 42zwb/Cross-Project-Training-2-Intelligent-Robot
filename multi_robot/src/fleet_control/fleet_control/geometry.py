"""Pure SE(2), occupancy-grid planning and formation routines (no simulator truth)."""

import heapq
import itertools
import math
import time
from functools import lru_cache
import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra


def angle(a):
    return math.atan2(math.sin(a), math.cos(a))


FORMATION_POSITION_TOLERANCE = 0.25
FORMATION_YAW_TOLERANCE = math.radians(15.0)
FORMATION_CLEARANCE_MARGIN = 0.14


def private_observation_grid(shared, data, resolution, origin):
    """Rank missing own observations without hiding confirmed shared obstacles."""
    from fleet_mapping.grid import fuse
    local = fuse([(data, resolution, *origin, (0., 0., 0.))],
                 shared.data.shape, shared.res, shared.origin)
    observations = shared.data.copy()
    observations[(local < 0) & (observations < 65)] = -1
    return Grid(observations, shared.res, shared.origin, shared.robot_radius, shared.region_margin)


def navigation_peer_radius(robot_radius, max_speed, exclusive=False):
    """Peer radius before adding this robot's Nav2 footprint inflation."""
    if exclusive:
        # Exclusive motion is granted only after conflicting holders have
        # stopped or their longer reservations expire. Keep the physical peer
        # footprint and sampling margin, without parallel-motion prediction.
        # The independent guard always retains its full predictive spacing.
        return robot_radius + .10 + .05
    return (robot_radius + 0.10 + 1.2 * max_speed
            + (0.6 * max_speed + 0.06) * 0.18 + 0.05)


def peer_obstacle_grid(shape, resolution, origin, positions, radius, base=None):
    """Copy a shared map and add peer disks; never mutate the input map."""
    if base is None:
        grid = np.full(shape, -1, dtype=np.int8)
    else:
        if np.shape(base) != tuple(shape):
            raise ValueError("peer overlay and shared map dimensions do not match")
        grid = np.array(base, dtype=np.int8, copy=True)
    # Include each cell touched by the conservative peer footprint.
    reach = radius + resolution * math.sqrt(2.0) / 2.0
    for x, y in positions:
        if not math.isfinite(x) or not math.isfinite(y):
            continue
        lo_x = max(0, int(math.floor((x - reach - origin[0]) / resolution)))
        hi_x = min(shape[1], int(math.ceil((x + reach - origin[0]) / resolution)))
        lo_y = max(0, int(math.floor((y - reach - origin[1]) / resolution)))
        hi_y = min(shape[0], int(math.ceil((y + reach - origin[1]) / resolution)))
        if lo_x >= hi_x or lo_y >= hi_y:
            continue
        yy, xx = np.ogrid[lo_y:hi_y, lo_x:hi_x]
        xx = origin[0] + (xx + 0.5) * resolution
        yy = origin[1] + (yy + 0.5) * resolution
        view = grid[lo_y:hi_y, lo_x:hi_x]
        view[(xx-x)**2 + (yy-y)**2 <= reach**2] = 100
    return grid


def formation_pass(poses, slots, assignment, robot_radius):
    """Check formation error and body separation using the shared acceptance policy."""
    if len(poses) != 3 or len(slots) != 3 or len(assignment) != 3:
        return False
    if sorted(assignment) != [0, 1, 2] or any(
        len(p) != 3 or not all(math.isfinite(v) for v in p) for p in list(poses) + list(slots)
    ):
        return False
    for robot_index, pose in enumerate(poses):
        target = slots[assignment[robot_index]]
        if (
            math.dist(pose[:2], target[:2]) > FORMATION_POSITION_TOLERANCE
            or abs(angle(pose[2] - target[2])) > FORMATION_YAW_TOLERANCE
        ):
            return False
    minimum_separation = 2.0 * robot_radius + FORMATION_CLEARANCE_MARGIN
    return all(
        math.dist(poses[i][:2], poses[j][:2]) >= minimum_separation
        for i in range(3)
        for j in range(i)
    )


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], angle(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def formation(shape, x, y, heading, spacing):
    if (
        not all(math.isfinite(v) for v in [x, y, heading, spacing])
        or not 0.7 <= spacing <= 3.0
    ):
        raise ValueError("间距必须在 0.7–3 m，所有数值必须有限。")
    if shape == "row":
        pts = [(0, -spacing), (0, 0), (0, spacing)]
    elif shape == "column":
        pts = [(-spacing, 0), (0, 0), (spacing, 0)]
    elif shape == "triangle":
        pts = [
            (spacing / math.sqrt(3), 0),
            (-spacing / (2 * math.sqrt(3)), -spacing / 2),
            (-spacing / (2 * math.sqrt(3)), spacing / 2),
        ]
    else:
        raise ValueError("队形仅支持 triangle、row、column。")
    return [compose((x, y, heading), (a, b, 0.0)) for a, b in pts]


def validate_regions(regions, starts, arena, margin=0.35, robot_radius=0.18):
    if len(regions) != 3:
        raise ValueError("需要三个矩形。")
    area = 0
    for i, r in enumerate(regions):
        if len(r) != 4 or not all(math.isfinite(v) for v in r):
            raise ValueError("区域必须是四个有限数值。")
        x0, y0, x1, y1 = r
        if (
            x1 - x0 < 2.0 * (margin + robot_radius + 0.03) + 0.2
            or y1 - y0 < 2.0 * (margin + robot_radius + 0.03) + 0.2
            or x0 < arena[0]
            or y0 < arena[1]
            or x1 > arena[2]
            or y1 > arena[3]
        ):
            raise ValueError("区域越界或过窄。")
        start_margin = margin + robot_radius + 0.03
        if (
            not x0 + start_margin <= starts[i][0] <= x1 - start_margin
            or not y0 + start_margin <= starts[i][1] <= y1 - start_margin
        ):
            raise ValueError(f"robot{i+1} 起点必须在区域安全边界内。")
        area += (x1 - x0) * (y1 - y0)
        for other in regions[:i]:
            if (
                min(x1, other[2]) - max(x0, other[0]) > 1e-6
                and min(y1, other[3]) - max(y0, other[1]) > 1e-6
            ):
                raise ValueError("区域不能重叠。")
    if abs(area - (arena[2] - arena[0]) * (arena[3] - arena[1])) > 1e-4:
        raise ValueError("三个区域必须覆盖整个场地。")
    return True


class Grid:
    def __init__(
        self,
        data,
        res=0.05,
        origin=(-6.0, -6.0),
        robot_radius=0.18,
        region_margin=0.35,
    ):
        self.data = np.asarray(data, dtype=np.int16)
        self.res = res
        self.origin = origin
        self.robot_radius = robot_radius
        self.region_margin = region_margin
        self.clearance_radius = robot_radius + 0.10
        self.region_clearance = region_margin + robot_radius + 0.03
        self.inter_robot_clearance = 2.0 * robot_radius + 0.14
        self.h, self.w = self.data.shape
        yy, xx = np.ogrid[:self.h, :self.w]
        self.world_x = np.broadcast_to(self.origin[0] + (xx + .5) * res, self.data.shape)
        self.world_y = np.broadcast_to(self.origin[1] + (yy + .5) * res, self.data.shape)
        self._gain_cache = {}
        self._route_cache = {}
        self.clearance = ndimage.distance_transform_edt(
            np.pad(self.data < 65, 1, constant_values=False)
        )[1:-1, 1:-1] * res
        self.free_clearance = ndimage.distance_transform_edt(
            np.pad(self.data == 0, 1, constant_values=False)
        )[1:-1, 1:-1] * res

    def cell(self, p):
        return (
            int(math.floor((p[1] - self.origin[1]) / self.res)),
            int(math.floor((p[0] - self.origin[0]) / self.res)),
        )

    def point(self, c):
        return (
            self.origin[0] + (c[1] + 0.5) * self.res,
            self.origin[1] + (c[0] + 0.5) * self.res,
        )

    def inside(self, c):
        return 0 <= c[0] < self.h and 0 <= c[1] < self.w

    def allowed(self, region=None, others=(), radius=None, other_clearance=None):
        if radius is None:
            radius = self.clearance_radius
        ok = (self.data == 0) & (self.free_clearance >= radius)
        x, y = self.world_x[:1, :], self.world_y[:, :1]
        if region is not None:
            ok &= (
                (x >= region[0] + self.region_clearance)
                & (x <= region[2] - self.region_clearance)
                & (y >= region[1] + self.region_clearance)
                & (y <= region[3] - self.region_clearance)
            )
        for p in others:
            ok &= (
                (x - p[0]) ** 2 + (y - p[1]) ** 2
                > (self.inter_robot_clearance if other_clearance is None else other_clearance)**2
            )
        return ok

    def astar(self, start, goal, ok, *, cost_only=False):
        """Find a safe path, optionally returning its cost without building the route."""
        if np.shape(ok) != self.data.shape:
            raise ValueError('planning mask and grid dimensions must match')
        s, t = self.cell(start), self.cell(goal)
        if not self.inside(s) or not self.inside(t) or not ok[t]:
            return None
        if not ok[s]:
            # Only permit a small initial clearance relaxation, never tunnel through a wall.
            if self.data[s] != 0 or self.clearance[s] < 0.19:
                return None
        # One blocked border removes eight bounds checks per expansion.
        # Row-major ids preserve the old (row, column) tie-break in the heap.
        stride = self.w + 2
        mask = np.zeros((self.h + 2, stride), dtype=bool)
        mask[1:-1, 1:-1] = ok
        walkable = memoryview(mask).cast('B')
        start_id = (s[0] + 1) * stride + s[1] + 1
        target_id = (t[0] + 1) * stride + t[1] + 1
        steps = ((0, 1), (0, -1), (stride, 0), (-stride, 0),
                 (stride, 1), (stride, -1), (-stride, 1), (-stride, -1))
        queue = [(0.0, 0.0, start_id)]
        cost = {start_id: 0.0}
        parent = {}
        seen = bytearray(mask.size)
        while queue:
            _, g, u = heapq.heappop(queue)
            if seen[u]:
                continue
            seen[u] = 1
            if u == target_id:
                if cost_only:
                    return g * self.res
                path = []
                while True:
                    path.append(self.point(divmod(u - stride - 1, stride)))
                    if u == start_id:
                        break
                    u = parent[u]
                path.reverse()
                return g * self.res, path
            for dy, dx in steps:
                v = u + dy + dx
                if not walkable[v] or seen[v]:
                    continue
                if dy and dx and (not walkable[u + dx] or not walkable[u + dy]):
                    continue
                ng = g + (1.41421356237 if dx and dy else 1.0)
                if ng < cost.get(v, math.inf):
                    cost[v] = ng
                    if not cost_only:
                        parent[v] = u
                    y, x = divmod(v - stride - 1, stride)
                    heapq.heappush(queue, (ng + math.hypot(y - t[0], x - t[1]), ng, v))
        return None

    def visible_unknown(self, cell, sensor_range=3.0):
        """Expected unknown area visible before the first mapped obstacle.

        Ray marching is used only to rank viewpoints; navigation still requires
        an entirely observed safe path. Unknown cells never become traversable.
        """
        key = (tuple(cell), sensor_range)
        if key in self._gain_cache:
            return self._gain_cache[key]
        if getattr(self, "_view_range", None) != sensor_range:
            self._view_range = sensor_range
            angles = np.linspace(-math.pi, math.pi, 180, endpoint=False)
            steps = np.arange(1, int(math.ceil(sensor_range / self.res)) + 1)
            self._view_rays = (np.rint(np.sin(angles[:, None]) * steps).astype(int),
                               np.rint(np.cos(angles[:, None]) * steps).astype(int))
        dy, dx = self._view_rays
        yy, xx = cell[0] + dy, cell[1] + dx
        inside = (yy >= 0) & (yy < self.h) & (xx >= 0) & (xx < self.w)
        values = self.data[np.clip(yy, 0, self.h - 1), np.clip(xx, 0, self.w - 1)]
        blocked = ~inside | (values >= 65)
        visible = ~np.maximum.accumulate(blocked, axis=1)
        ids = np.unique((yy * self.w + xx)[visible & (values < 0)])
        gain = len(ids) * self.res**2
        self._gain_cache[key] = gain
        return gain

    def route_field(self, start, region=None, others=()):
        """One compiled shortest-path search per robot, shared by all viewpoints."""
        root = self.cell(start)
        key = (root, tuple(region) if region is not None else None,
               tuple(tuple(p[:2]) for p in others))
        if key in self._route_cache:
            return self._route_cache[key]
        ok = self.allowed(region, others=others,
                          other_clearance=max(.8, self.inter_robot_clearance))
        if not self.inside(root) or (not ok[root] and
                (self.data[root] != 0 or self.clearance[root] < .19)):
            return None
        ok[root] = True
        ids = np.arange(self.h*self.w).reshape(self.h,self.w)
        sources, targets, weights = [], [], []
        for dy,dx in [(0,1),(1,-1),(1,0),(1,1)]:
            y0,y1 = max(0,-dy),min(self.h,self.h-dy)
            x0,x1 = max(0,-dx),min(self.w,self.w-dx)
            allowed = ok[y0:y1,x0:x1] & ok[y0+dy:y1+dy,x0+dx:x1+dx]
            if dy and dx:
                allowed &= ok[y0:y1,x0+dx:x1+dx] & ok[y0+dy:y1+dy,x0:x1]
            a = ids[y0:y1,x0:x1][allowed]
            b = ids[y0+dy:y1+dy,x0+dx:x1+dx][allowed]
            sources.extend([a,b]);targets.extend([b,a])
            weights.extend([np.full(len(a),math.hypot(dy,dx)*self.res)]*2)
        graph = csr_matrix((np.concatenate(weights),
                            (np.concatenate(sources),np.concatenate(targets))),
                           shape=(self.h*self.w,)*2)
        distances, parents = dijkstra(graph, directed=True, indices=root[0]*self.w+root[1],
                                      return_predecessors=True)
        field = (distances.reshape(self.data.shape),parents,ok,root)
        if len(self._route_cache) >= 6:
            self._route_cache.pop(next(iter(self._route_cache)))
        self._route_cache[key] = field
        return field

    def field_route(self, field, goal):
        cell = self.cell(goal)
        if field is None or not self.inside(cell) or not math.isfinite(field[0][cell]):
            return None
        distances, parents, _, root = field
        index, source = cell[0]*self.w+cell[1], root[0]*self.w+root[1]
        path = [cell]
        while index != source:
            index = int(parents[index])
            if index < 0 or len(path) > self.h*self.w:
                return None
            path.append(divmod(index,self.w))
        return float(distances[cell]), [self.point(c) for c in path[::-1]]

    def frontiers(
        self, start, region, reserved=(), blacklist=(), visits=(), min_travel=False,
        target_mask=None, others=(), observation_grid=None,
    ):
        field = self.route_field(start,region,others)
        if field is None:
            return None
        # Filter connectivity BEFORE ranking. A large unreachable pocket must
        # not occupy every slot in the old top-12 candidate shortlist.
        ok = field[2] & np.isfinite(field[0])
        # A partition limits the path, not the laser's field of view. A robot
        # with an observed region can still help by looking across its boundary
        # from a safe viewpoint inside that region while its peers work.
        observation = observation_grid if observation_grid is not None else self
        if (observation.data.shape != self.data.shape or observation.res != self.res
                or observation.origin != self.origin):
            raise ValueError('observation and navigation grids must share coordinates')
        unknown = observation.data < 0
        if not unknown.any() and not min_travel:
            return None
        near = ndimage.distance_transform_edt(~unknown) * self.res
        band = ok & (near < (2.5 if observation_grid is not None else 1.0))
        if target_mask is not None:
            band &= target_mask
        stride = max(1, int(round(0.30 / self.res)))
        sample = np.zeros_like(band)
        sample[::stride, ::stride] = band[::stride, ::stride]
        # Also retain a representative of every thin/small frontier component;
        # a fixed sampling lattice alone can miss a corner entirely.
        pieces, _ = ndimage.label(band)
        sampled_labels = set(pieces[sample])
        for label, bounds in enumerate(ndimage.find_objects(pieces), 1):
            if bounds is None or label in sampled_labels:
                continue
            cells = np.argwhere(pieces[bounds] == label)
            if len(cells):
                cell = cells[len(cells) // 2] + [bounds[0].start, bounds[1].start]
                sample[tuple(cell)] = True
        coords = np.argwhere(sample)
        active_blacklist = [q for q in blacklist if len(q) < 4 or q[3] > time.monotonic()]
        candidates = []
        for cy, cx in coords:
            p = self.point((cy, cx))
            dist = float(field[0][cy,cx])
            if (
                dist < 0.35
                or any(
                    math.dist(p, q[:2]) < max(0.65, self.inter_robot_clearance)
                    for q in reserved
                )
                or any(math.dist(p, q[:2]) < 0.55 for q in active_blacklist)
            ):
                continue
            gain = observation.visible_unknown((cy, cx))
            if gain < 0.015:
                continue
            novelty = min([math.dist(p, q[:2]) for q in visits[-16:]] or [3.0])
            score = (3.0 * math.log1p(gain) + min(novelty, 2.0) * 0.5
                     - 1.5 * math.exp(-(novelty / 0.5)**2) - dist * 0.35)
            candidates.append((score, p, gain))
        # If frontiers are exhausted before a robot has participated, choose a new
        # sensor viewpoint in its *observed* connected free area, never a fixed patrol.
        if not candidates and min_travel:
            for cy in range(3, self.h, 12):
                for cx in range(3, self.w, 12):
                    if not ok[cy, cx]:
                        continue
                    p = self.point((cy, cx))
                    dist = math.dist(start[:2], p)
                    if dist < 1.2 or any(math.dist(p, q[:2]) < 0.55 for q in active_blacklist):
                        continue
                    novelty = min([math.dist(p, q[:2]) for q in visits] or [3.0])
                    candidates.append(
                        (
                            min(novelty, 3.0) * 0.3
                            - dist * 0.03,
                            p,
                            0.0,
                        )
                    )
        skipped = []
        for score, p, gain in sorted(candidates, reverse=True):
            if any(
                math.dist(p, q) < max(0.8, self.inter_robot_clearance + 0.2)
                for q in skipped
            ):
                continue
            route = self.field_route(field, p)
            if route:
                return (score, p, route,
                        {"visible_unknown_m2": gain, "route_length": route[0],
                         "viewpoints": len(candidates)})
            # Retain the original shortlist spacing if reconstruction fails.
            skipped.append(p)
            if len(skipped) >= 16:
                break
        return None

    def assign_frontier(self, poses, blacklists, visits):
        """Shared targets; their owner always has the shortest feasible route."""
        fields, proposals = {}, []
        history = [p for name in poses for p in visits[name]]
        for name, pose in poses.items():
            others = [p for other,p in poses.items() if other != name]
            fields[name] = self.route_field(pose,None,others)
            proposal = self.frontiers(pose,None,blacklist=blacklists[name],visits=history,others=others)
            if proposal is not None:
                proposals.append(proposal)
        best = None
        for proposal in proposals:
            point, gain = proposal[1], proposal[3]["visible_unknown_m2"]
            costs = {}
            for name, pose in poses.items():
                route = self.field_route(fields[name],point)
                forbidden = any(math.dist(point,q[:2]) < .55 for q in blacklists[name]
                                if len(q)<4 or q[3]>time.monotonic())
                costs[name] = route[0] if route and not forbidden and math.dist(pose[:2],point)>=.35 else None
            feasible = [(cost,name) for name,cost in costs.items() if cost is not None]
            if not feasible:
                continue
            cost, owner = min(feasible)
            novelty = min([math.dist(point,p[:2]) for p in history[-16:]] or [3.])
            score = 3*math.log1p(gain)+min(novelty,2)*.5-1.5*math.exp(-(novelty/.5)**2)-.35*cost
            if best is None or score > best["result"][0]:
                info = dict(proposal[3],route_length=cost,route_costs_m=costs,
                            assignment_policy="shortest-safe-route-v1")
                best = dict(robot=owner,result=(score,point,self.field_route(fields[owner],point),info))
        return best

    def region_escape(self, start, region, reserved=(), blacklist=(), visits=()):
        """Find a live-map frontier whose known-safe route needs a region exit."""
        cell = self.cell(start)
        if not self.inside(cell):
            return None
        labels, _ = ndimage.label(self.allowed(region))
        component = labels[cell]
        locally_reachable = labels == component if component else np.zeros(labels.shape, bool)
        yy, xx = np.indices(labels.shape)
        x = self.origin[0] + (xx + 0.5) * self.res
        y = self.origin[1] + (yy + 0.5) * self.res
        blocked = (~locally_reachable & (x >= region[0]) & (x <= region[2])
                   & (y >= region[1]) & (y <= region[3]))
        return self.frontiers(start, None, reserved, blacklist, visits, target_mask=blocked)


def turn_clearance_mask(mask, resolution, radius):
    """Inset an existing partition by one additional robot radius and cell."""
    depth = ndimage.distance_transform_edt(np.pad(mask, 1))[1:-1, 1:-1]*resolution
    return depth > radius+resolution


def region_entry_margin(robot_radius, region_margin, resolution):
    """The region mask plus the planner's footprint and raster clearance."""
    return region_margin+robot_radius+.03+(robot_radius+.10)+resolution


def region_return(grid, pose, mask):
    """Nearest reachable observed cell safely inside the assigned region.

    A fixed initial seed may have become unknown after a member restarts. A
    region boundary can still be reached without inventing a free route there.
    """
    # The region becomes occupied outside this mask in the local planner.
    # Reaching its first free cell is insufficient: the footprint and Nav2's
    # 8 cm goal tolerance must leave a usable route after regional filtering.
    depth = ndimage.distance_transform_edt(np.pad(mask, 1))[1:-1, 1:-1]*grid.res
    interior = depth >= grid.clearance_radius+.12+2*grid.res
    allowed = grid.allowed()
    yy, xx = np.where(allowed & interior)
    if not len(xx):
        return None
    points = np.column_stack([grid.origin[0]+(xx+.5)*grid.res,
                              grid.origin[1]+(yy+.5)*grid.res])
    # A return exactly at the clearance limit easily crosses it again
    # while Nav2 turns towards the next frontier. Prefer a short additional
    # inward move, but retain the original admissible set in narrow aisles.
    room = depth[yy, xx] - (grid.clearance_radius+.12+2*grid.res)
    distance = np.linalg.norm(points-pose[:2], axis=1)
    ranked = np.argsort(distance + 1.5*np.maximum(0., .30-room), kind='stable')
    tried = []
    for index in ranked:
        point = points[index]
        if any(math.dist(point, p) < .25 for p in tried):
            continue
        tried.append(point)
        route = grid.astar(pose, point, allowed)
        if route:
            return (float(point[0]), float(point[1]), math.atan2(point[1]-pose[1], point[0]-pose[0]))
        if len(tried) >= 30:
            break
    return None


def plan_formation(grid, poses, slots, peer_clearance=None):
    if peer_clearance is None:
        peer_clearance = grid.inter_robot_clearance

    @lru_cache(maxsize=16)
    def allowed_with_peers(blockers):
        return grid.allowed(others=blockers, other_clearance=peer_clearance)

    @lru_cache(maxsize=128)
    def route_between(start, target, blockers):
        return grid.astar(start, target, allowed_with_peers(blockers))

    def formation_route(mover, target, current):
        # Path feasibility depends on each stationary peer's current position.
        blockers = tuple(sorted(tuple(p[:2]) for j, p in enumerate(current) if j != mover))
        return route_between(tuple(current[mover][:2]), tuple(target[:2]), blockers)

    permutations = tuple(itertools.permutations(range(3)))
    best = None
    for assign in permutations:
        for order in permutations:
            current = [tuple(p) for p in poses]
            routes = []
            total = 0.0
            for i in order:
                if best is not None and total >= best[0]:
                    break
                target = slots[assign[i]]
                if math.dist(current[i][:2], target[:2]) < 0.08:
                    if any(math.dist(target[:2], p[:2]) <= peer_clearance
                           for j, p in enumerate(current) if j != i):
                        break
                    routes.append((i, target, []))
                    current[i] = target
                    continue
                result = formation_route(i, target, current)
                if result is None:
                    break
                total += result[0]
                routes.append((i, target, result[1]))
                current[i] = target
            if len(routes) == 3 and (best is None or total < best[0]):
                best = (total, assign, routes)
    if best:
        return best
    # Resolve a cycle with one observed, safe temporary holding point.
    ok = grid.allowed()
    yy, xx = np.where(ok)
    samples = [grid.point((y, x)) for y, x in zip(yy[::160], xx[::160])]
    occupied = list(poses) + list(slots)
    for mover in range(3):
        for p in sorted(samples, key=lambda p: math.dist(p, poses[mover][:2]))[:40]:
            if (
                min(math.dist(p, q[:2]) for q in occupied)
                < max(0.8, peer_clearance + 0.2)
            ):
                continue
            r = formation_route(mover, p, poses)
            if not r:
                continue
            moved = list(poses)
            moved[mover] = (p[0], p[1], poses[mover][2])
            # Enumerate directly here to bound staging to exactly one temporary move.
            for assign in permutations:
                for order in permutations:
                    current = list(moved)
                    routes = [(mover, moved[mover], r[1])]
                    total = r[0]
                    for i in order:
                        target = slots[assign[i]]
                        path = formation_route(i, target, current)
                        if path is None:
                            break
                        routes.append((i, target, path[1]))
                        total += path[0]
                        current[i] = target
                    if len(routes) == 4:
                        return total, assign, routes
    return None
