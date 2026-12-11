"""Eight-neighbour A*; distances and heuristic in cell widths."""
import heapq
import math

MOVES = [(i,j,math.hypot(i,j)) for i in (-1,0,1) for j in (-1,0,1) if i or j]


def octile(a,b):
    x,y = sorted((abs(a[0]-b[0]),abs(a[1]-b[1])))
    return y+(math.sqrt(2)-1)*x


def search(grid,start,goal):
    if not grid.free(start) or not grid.free(goal):
        return []
    costs = {start:0.0}
    parents = {start:None}
    queue = [(octile(start,goal),0.0,start)]
    while queue:
        _,g,cell = heapq.heappop(queue)
        if g != costs[cell]:
            continue
        if cell == goal:
            path = []
            while cell is not None:
                path.append(cell)
                cell = parents[cell]
            return path[::-1]
        x,y = cell
        for dx,dy,step in MOVES:
            nb = (x+dx,y+dy)
            if not grid.free(nb) or (dx and dy and
                    (not grid.free((x+dx,y)) or not grid.free((x,y+dy)))):
                continue
            ng = g+step
            if ng < costs.get(nb,math.inf)-1e-10:
                costs[nb],parents[nb] = ng,cell
                heapq.heappush(queue,(ng+octile(nb,goal),ng,nb))
    return []


def simplify(grid, points, shortcut):
    if len(points)<3:
        return points
    # Baseline retains every change in A* direction.
    corners = [points[0]]
    for a,b,d in zip(points,points[1:],points[2:]):
        u,v = (b[0]-a[0],b[1]-a[1]),(d[0]-b[0],d[1]-b[1])
        if abs(u[0]*v[1]-u[1]*v[0])>1e-9 or u[0]*v[0]+u[1]*v[1] <= 0:
            corners.append(b)
    corners.append(points[-1])
    if not shortcut:
        return corners
    result = [corners[0]]
    index = 0
    while index < len(corners)-1:
        end = len(corners)-1
        while end>index+1 and not grid.clear(corners[index],corners[end]):
            end -= 1
        result.append(corners[end])
        index = end
    return result
