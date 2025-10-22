# path_planning.py
import heapq
import config  # 【新增】导入config


class Node:
    # ... (Node类保持不变) ...
    def __init__(self, parent=None, position=None):
        self.parent = parent
        self.position = position
        self.g = 0;
        self.h = 0;
        self.f = 0

    def __eq__(self, other):
        return self.position == other.position

    def __lt__(self, other):
        return self.f < other.f

    def __hash__(self):
        return hash(self.position)


def find_path_astar(slam_map, costmap, visit_map, start, end):  # 【修改】新增visit_map参数
    """
    A* pathfinding with safety (costmap) and traversal (visit_map) costs.
    """
    start_node = Node(None, start)
    end_node = Node(None, end)

    open_list = []
    closed_set = set()
    heapq.heappush(open_list, start_node)

    while len(open_list) > 0:
        current_node = heapq.heappop(open_list)
        closed_set.add(current_node.position)

        if current_node == end_node:
            path = []
            current = current_node
            while current is not None:
                path.append(current.position)
                current = current.parent
            return path[::-1]

        for new_position in [(0, -1), (0, 1), (-1, 0), (1, 0), (-1, -1), (-1, 1), (1, -1), (1, 1)]:
            node_position = (current_node.position[0] + new_position[0],
                             current_node.position[1] + new_position[1])

            if not (0 <= node_position[0] < slam_map.shape[1] and
                    0 <= node_position[1] < slam_map.shape[0]):
                continue
            if slam_map[node_position[1], node_position[0]] > 0.1:
                continue
            if node_position in closed_set:
                continue

            child = Node(current_node, node_position)

            # 【核心修改】g值 = 父节点g值 + 安全成本 + 访问成本
            safety_cost = costmap[node_position[1], node_position[0]]
            visit_cost = visit_map[node_position[1], node_position[0]]

            child.g = current_node.g + safety_cost + (config.VISIT_COST_WEIGHT * visit_cost)

            child.h = ((child.position[0] - end_node.position[0]) ** 2) + \
                      ((child.position[1] - end_node.position[1]) ** 2)
            child.f = child.g + child.h

            is_in_open_list = False
            for open_node in open_list:
                if child == open_node and child.g >= open_node.g:
                    is_in_open_list = True
                    break
            if is_in_open_list:
                continue

            heapq.heappush(open_list, child)
    return None