import math
from astar import search, simplify
from config import LAYOUT


def plan_to_bay(grid, start, bay, shortcut):
    approach,goal = tuple(bay['approach']),tuple(bay['goal'])
    if not grid.clear(approach,goal):
        return []
    cells = search(grid,grid.cell(start),grid.cell(approach))
    if not cells:
        return []
    points = [tuple(start),*[grid.world(c) for c in cells],approach]
    path = simplify(grid,points,shortcut)+[goal]
    return path if grid.valid_path(path) else []


def select(grid,start,requested,automatic=False,shortcut=False):
    bays = LAYOUT['bays']
    if requested not in bays:
        return None, []
    candidates = [requested] if not automatic else [requested]+[b for b in bays if b!=requested]
    options = []
    for name in candidates:
        if bays[name]['occupied']:
            continue
        path = plan_to_bay(grid,start,bays[name],shortcut)
        if path:
            if name==requested:
                return name,path
            options.append((sum(math.dist(a,b) for a,b in zip(path,path[1:])),name,path))
    if options:
        _,name,path=min(options)
        return name,path
    return None,[]
