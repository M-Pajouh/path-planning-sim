import heapq
import numpy as np

def is_free(grid, cell):
    row, col = cell
    rows, cols = grid.shape
    if (not((0 <= row < rows) and (0 <= col < cols))):
        return False
    if (grid[row, col]==1):
        return False
    return True


def get_neighbors(grid, cell):
    row, col = cell
    moves = [(-1, 0),(0, -1),(1, 0),(0, 1)]
    result = []
    for dr, dc in moves:
        if (is_free(grid, (row+dr, col+dc))):
            result.append((row+dr, col+dc))
    return result


def dijkstra(grid, start, goal):
    open_list = []
    heapq.heappush(open_list, (0, start))   
    g = {start: 0}                          
    parent = {}  

    while open_list:
        cost, current = heapq.heappop(open_list) 
        if current == goal:
            break
        for neighbor in get_neighbors(grid, current):
            new_g = cost+1
            if neighbor not in g or new_g < g[neighbor]:
                g[neighbor] = new_g
                parent[neighbor] = current
                heapq.heappush(open_list, (new_g, neighbor))

    path = [goal]
    node = goal
    while node != start:
        node = parent[node]          
        path.append(node)
    path.reverse()           
    return path


def get_neighbors8(grid, cell):
    row, col = cell
    moves = [(-1, 0),(0, -1),(1, 0),(0, 1),(-1, 1),(1, 1),(-1, -1),(1, -1)]
    result = []
    for dr, dc in moves:
        if (is_free(grid, (row+dr, col+dc))):
            result.append((row+dr, col+dc))
    return result


def dijkstra8(grid, start, goal):
    open_list = []
    heapq.heappush(open_list, (0, start))   
    g = {start: 0}                          
    parent = {}  

    while open_list:
        cost, current = heapq.heappop(open_list) 
        if current == goal:
            break
        for neighbor in get_neighbors8(grid, current):
            if neighbor[0] != current[0] and neighbor[1] != current[1]:
                step = 1.41
            else:
                step = 1
            new_g = cost+step
            if neighbor not in g or new_g < g[neighbor]:
                g[neighbor] = new_g
                parent[neighbor] = current
                heapq.heappush(open_list, (new_g, neighbor))

    path = [goal]
    node = goal
    while node != start:
        node = parent[node]          
        path.append(node)
    path.reverse()           
    return path, g[goal]


def get_neighbors8T(grid, cell):
    row, col = cell
    moves = [(-1, 0),(0, -1),(1, 0),(0, 1),(-1, 1),(1, 1),(-1, -1),(1, -1)]
    result = []
    for dr, dc in moves:
        if (is_free(grid, (row+dr, col+dc)) and is_free(grid, (row+dr, col)) and is_free(grid, (row, col+dc))):
            result.append((row+dr, col+dc))
    return result


def dijkstra8T(grid, start, goal):
    open_list = []
    heapq.heappush(open_list, (0, start))   
    g = {start: 0}                          
    parent = {}  

    while open_list:
        cost, current = heapq.heappop(open_list) 
        if current == goal:
            break
        for neighbor in get_neighbors8T(grid, current):
            if neighbor[0] != current[0] and neighbor[1] != current[1]:
                step = np.sqrt(2)
            else:
                step = 1
            new_g = cost+step
            if neighbor not in g or new_g < g[neighbor]:
                g[neighbor] = new_g
                parent[neighbor] = current
                heapq.heappush(open_list, (new_g, neighbor))

    path = [goal]
    node = goal
    while node != start:
        node = parent[node]          
        path.append(node)
    path.reverse()           
    return path, g[goal], len(g)


def h(cell, goal):
    dr = cell[0] - goal[0]
    dc = cell[1] - goal[1]
    return np.sqrt(dr**2 + dc**2)


def astar(grid, start, goal):
    open_list = []
    heapq.heappush(open_list, (0, start))   
    g = {start: 0}                          
    parent = {}  

    while open_list:
        cost, current = heapq.heappop(open_list) 
        if current == goal:
            break
        for neighbor in get_neighbors8T(grid, current):
            if neighbor[0] != current[0] and neighbor[1] != current[1]:
                step = np.sqrt(2)
            else:
                step = 1
            new_g = g[current]+step
            if neighbor not in g or new_g < g[neighbor]:
                g[neighbor] = new_g
                parent[neighbor] = current
                heapq.heappush(open_list, (new_g + h(neighbor, goal), neighbor))

    path = [goal]
    node = goal
    while node != start:
        node = parent[node]          
        path.append(node)
    path.reverse()         
    return path, g[goal], len(g)


def line_of_sight(grid, a, b):
    n = int(4 * h(a, b)) + 1
    for t in np.linspace(0, 1, n + 1):
        row = a[0] + t * (b[0]-a[0])    
        col = a[1] + t * (b[1]-a[1])    
        cell = (int(round(row)), int(round(col)))
        if not is_free(grid, cell):
            return False
    return True


def theta_star(grid, start, goal):
    open_list = []
    heapq.heappush(open_list, (0, start))   
    g = {start: 0}                          
    parent = {start: start} 

    while open_list:
        cost, current = heapq.heappop(open_list) 
        if current == goal:
            break
        for neighbor in get_neighbors8T(grid, current):
            p = parent[current]
            if line_of_sight(grid, p, neighbor):   
                new_parent = p
                new_g = g[p] + h(p, neighbor)
            else:                                  
                new_parent = current
                new_g = g[current] + h(current, neighbor)
            if neighbor not in g or new_g < g[neighbor]:
                g[neighbor] = new_g
                parent[neighbor] = new_parent
                heapq.heappush(open_list, (new_g + h(neighbor, goal), neighbor))

    path = [goal]
    node = goal
    while node != start:
        node = parent[node]          
        path.append(node)
    path.reverse()         
    return path, g[goal], len(g)


def inflate(grid, r):
    new = grid.copy()
    rows, cols = grid.shape
    for row in range(rows):
        for col in range(cols):
            if grid[row, col] == 1:
                new[max(row-r, 0):row+r+1, max(col-r, 0):col+r+1] = 1
    return new


