import rclpy
from rclpy.node import Node
import networkx as nx
import pickle
import subprocess
from rmf_fleet_msgs.msg import FleetState
import os
import matplotlib.pyplot as plt
from collections import deque
from time import sleep
import time
import random
# REVERT TO the one before SIMULATED PATHS If this doesnt work out
def draw_graph(G, visited_edges):
    edge_colors = []
    for u, v in G.edges:
        if (u, v) in visited_edges or (v, u) in visited_edges:
            edge_colors.append('green')
        else:
            edge_colors.append('red')
    pos = {node: (G.nodes[node]['x'], G.nodes[node]['y']) for node in G.nodes}
    nx.draw(G, pos, with_labels=True, edge_color=edge_colors, node_color='lightblue', node_size=500)
    plt.title("Visited (green) vs Unvisited (red) edges")
    plt.show()

def load_graph(filename="rmf_graph.gpickle"):
    target_dir = os.path.expanduser("~/Documents/rmf_tests_ws/src/rmf_tests/rmf_tests_maps/src")
    os.makedirs(target_dir, exist_ok=True)
    full_path = os.path.join(target_dir, filename)
    with open(full_path, "rb") as f:
        return pickle.load(f)

def all_edges_visited(G, visited_edges):
    return all((u, v) in visited_edges or (v, u) in visited_edges for u, v in G.edges)

def find_stray_edge_goal(G, current, visited_nodes, visited_edges, excluded_goals):
    #TODO: Find multiple stray edge goals
    for neighbor in G.neighbors(current):
        if neighbor in visited_nodes and (current, neighbor) not in visited_edges and (neighbor, current) not in visited_edges and neighbor not in excluded_goals:
            return neighbor
        # If no stray edge found, look for single-neighbor nodes
        elif len(list(G.neighbors(neighbor))) == 1 and neighbor not in visited_nodes and neighbor not in excluded_goals:
            return neighbor
    return None

def select_best_goal_parameterized(G, candidates, robot_pos_list, visited_edges, visited_nodes, excluded_goals):
    best_score = -float('inf')
    best_goal = None

    for goal in candidates:
        if goal in excluded_goals:
            continue
        for source in robot_pos_list:
            try:
                path = nx.shortest_path(G, source=source, target=goal, weight='weight')
                cost = nx.path_weight(G, path, weight='weight')
            except nx.NetworkXNoPath:
                continue

            new_edges = sum(
                1 for i in range(len(path) - 1)
                if (path[i], path[i+1]) not in visited_edges and (path[i+1], path[i]) not in visited_edges
            )
            if cost == 0:
                continue
            #score = new_edges / cost
            #score = cost
            alpha = 1.0  # weight for new edge coverage
            beta = 0.2   # weight to reward shorter goals

            # Score = weighted coverage + cheapness
            score = (alpha * new_edges) - (beta * cost)
            if score > best_score:
                best_score = score
                best_goal = goal
    
    return best_goal
#TODO DONE: Add zoomed in leaf node checking. Aka when a goal is selected, check if any of its neighbours lead firectly to an unvisited leaf node without any branches in path, aka the goal should have at most 2 neighbours.
#TODO: Might consider adding a queue of stray edge goals and directly assign them to one robot which is closest. 
#TODO: Keep track of all goals dispatched so that they are not selected again. Or alternatively, exlude all goals that are visited nodes.
#TODO: Create a circular check when a selected goal has neighbours that are connected to each other through another unbranched direct route. Add goals in a queue, and dispatch both of them at once.
# One refined goal should be the node that a direct neighbour of the selected goal node, and the other refined goal should be the node that has a shortest path that takes the circular path instead of going backwards on the path and reaching the selected goal without going through the first refined goal. This second refined goal should be dispatched first, then the first refined goal. 
def select_best_goal(G, candidates, robot_pos_list, visited_edges, visited_nodes, excluded_goals):
    best_score = -float('inf')
    best_goal = None
    def find_leaf_from_branch(G, start):
        """
        Follows both neighbors of a degree-2 node, trying to reach a leaf node (degree 1)
        without crossing a junction (degree > 2). Returns the leaf node if one path is valid.
        """
        neighbors = list(G.neighbors(start))
        if len(neighbors) == 1:
            return start  # It's already a leaf

        if len(neighbors) != 2:
            return None  # Not a branch

        for direction in neighbors:
            current = direction
            prev = start
            while True:
                deg = G.degree[current]
                if deg == 1:
                    return current  # Found a leaf at the end
                elif deg > 2:
                    break  # Hit a junction, abandon this direction

                # Continue walking the line
                next_nodes = [n for n in G.neighbors(current) if n != prev]
                if not next_nodes:
                    break  # Dead end
                prev, current = current, next_nodes[0]

        return None  # No valid leaf found
    
    def refine_goal_if_in_ring(G, goal, visited_nodes):
        """
        If the goal lies in a circular subgraph with one exit (degree > 2),
        return the farthest node on the ring from the exit node.
        Otherwise, return the goal unchanged.
        """
        cycles = nx.cycle_basis(G)

        for cycle in cycles:
            if goal not in cycle:
                continue

            # Count how many nodes in the cycle are 'exit nodes' (degree > 2)
            exit_nodes = [n for n in cycle if G.degree[n] > 2]
            if len(exit_nodes) != 1:
                continue  # Skip if there's not exactly one exit

            exit_node = exit_nodes[0]

            # Build the subgraph for the ring
            ring_subgraph = G.subgraph(cycle)

            # Exclude already visited nodes
            unvisited_nodes = [n for n in cycle if n not in visited_nodes]
            if not unvisited_nodes:
                continue

            # Find farthest node from exit along the ring
            max_len = -1
            best_node = None
            for node in unvisited_nodes:
                try:
                    path = nx.shortest_path(ring_subgraph, source=exit_node, target=node)
                    if len(path) > max_len:
                        max_len = len(path)
                        best_node = node
                except nx.NetworkXNoPath:
                    continue

            if best_node:
                return best_node

        return goal  # Not in a valid ring, return as-is


    for goal in candidates:
        if goal in excluded_goals:
            continue

        # Count number of unvisited edges connected to this goal
        local_unvisited_edges = sum(
            1 for neighbor in G.neighbors(goal)
            if (goal, neighbor) not in visited_edges and (neighbor, goal) not in visited_edges
        )
        if local_unvisited_edges == 0:
            continue

        for source in robot_pos_list:
            try:
                path = nx.shortest_path(G, source=source, target=goal)
                cost = nx.path_weight(G, path, weight='weight')
            except nx.NetworkXNoPath:
                continue

            path_new_edges = sum(
                1 for i in range(len(path) - 1)
                if (path[i], path[i+1]) not in visited_edges and (path[i+1], path[i]) not in visited_edges
            )

            if cost == 0:
                continue

            gain = local_unvisited_edges
            fragment_bonus = 0.5 if goal in visited_nodes else 1.0

            hop_penalty = 0.0
            for ex_goal in excluded_goals:
                try:
                    hop_dist = nx.shortest_path_length(G, source=goal, target=ex_goal)
                    if hop_dist == 1:
                        hop_penalty += 0.5  # direct neighbor
                    elif hop_dist == 2:
                        hop_penalty += 0.2  # 2-hops away
                    # No penalty if ≥3
                except nx.NetworkXNoPath:
                    continue

            score = ((gain * path_new_edges * fragment_bonus) / cost) - hop_penalty

            if score > best_score:
                best_score = score
                best_goal = goal

    if best_goal:
        leaf_candidate = find_leaf_from_branch(G, best_goal)
        if leaf_candidate and leaf_candidate not in visited_nodes:
            return leaf_candidate
        refined_goal = refine_goal_if_in_ring(G, best_goal, visited_nodes)
        return refined_goal

    return best_goal

def select_frontier_goal(G, robot_pos_list, visited_nodes, visited_edges, excluded_goals):
    """
    Pick a node that has at least one unvisited edge.
    Randomly choose among unvisited neighbors to encourage coverage.
    """
    for node in G.nodes:
        if node in excluded_goals or node in robot_pos_list:
            continue
        # Look for neighbors with unvisited edges
        unvisited_neighbors = [
            neighbor for neighbor in G.neighbors(node)
            if (node, neighbor) not in visited_edges and (neighbor, node) not in visited_edges
        ]
        if unvisited_neighbors:
            # Return a random neighbor to explore unvisited edge
            return random.choice(unvisited_neighbors)
    return None
   
def select_random_goal(G, robot_pos_list, visited_nodes, visited_edges, excluded_goals):
    candidates = [n for n in G.nodes
        if n not in excluded_goals and n not in robot_pos_list
        and any((n, neighbor) not in visited_edges and (neighbor, n) not in visited_edges for neighbor in G.neighbors(n))
    ]
    if candidates:
        return random.choice(candidates)
    return None

#TODO: Perhaps try One fleet for each robot. Doesnt seem that best robot is allocated in the chosen fleet.
class EdgeCoveragePlannerNode(Node):
    def __init__(self):
        super().__init__('edge_coverage_planner')
        self.get_logger().info("Loading graph...")
        self.G = load_graph("rmf_graph.gpickle")
        PIXEL_SCALE = 400  # Max pixel value used in generator
        METER_SCALE = 10.0  # Desired real-world size
        scale_factor = METER_SCALE / PIXEL_SCALE
        for node in self.G.nodes:
            if 'x' in self.G.nodes[node] and 'y' in self.G.nodes[node]:
                self.G.nodes[node]['x'] *= scale_factor
                self.G.nodes[node]['y'] *= scale_factor

        self.visited_edges = set()
        self.visited_nodes = set()
        self.recent_dispatched_goals = deque(maxlen=2)
        self.robot_names = ['tinyRobot1', 'tinyRobot2'] #['tinyRobot1', 'tinyRobot2', 'tinyRobot3'] # ['tinyRobot1', 'tinyRobot2', 'tinyRobot3', tinyRobot4'] #['tinyRobot1', 'tinyRobot2', 'tinyRobot3', tinyRobot4', 'tinyRobot5']
        self.robot_positions = {}   # current
        self.robot_prev_positions = {}  # previous
        self.robot_busy_status = {}

        for robot_name in self.robot_names:
            start_node = next((n for n, d in self.G.nodes(data=True) if d.get('start_pos') == robot_name), None)
            if not start_node:
                self.get_logger().warn(f"No start node found for {robot_name}, using fallback.")
                start_node = list(self.G.nodes)[0]
            self.robot_positions[robot_name] = start_node
            self.robot_prev_positions[robot_name] = start_node
            self.visited_nodes.add(start_node)
            self.get_logger().info(f"Starting {robot_name} at node {start_node}")

        self.create_subscription(FleetState, '/fleet_states', self.fleet_state_callback, 10)
        #self.timer = self.create_timer(5, self.planner_loop) # 2 seconds seems too fast for it.
        self.start_time = time.time()

        self.schedule_next_planner_loop()

    def schedule_next_planner_loop(self, delay_sec=25.0):
        def timer_callback():
            #self.planner_loop()
            self.planner_loop_baseline()
            self.next_timer.destroy()  # one-shot timer
        self.next_timer = self.create_timer(delay_sec, timer_callback)

    def find_nearest_node(self, x, y, prev_node):
        #TODO: Refine this search by checking what prev node the robot was in, and what possible nodes that can robot go to aka neighbours
        # This will help reduce the chance a nearby unconnected node is selected
        # Above Implemented
        DISTANCE_THRESHOLD_SQ = 0.006
        candidates = list(self.G.neighbors(prev_node))
        # Fallback to all nodes if needed
        if not candidates:
            candidates = list(self.G.nodes)

        # Find the nearest candidate within distance threshold
        min_dist_sq = float('inf')
        closest_node = None
        for node in candidates:
            data = self.G.nodes[node]
            if 'x' not in data or 'y' not in data:
                continue
            dx = data['x'] - x
            dy = data['y'] - y
            dist_sq = dx * dx + dy * dy
            if dist_sq < min_dist_sq:
                min_dist_sq = dist_sq
                closest_node = node

        if min_dist_sq <= DISTANCE_THRESHOLD_SQ:
            return closest_node
        else:
            return prev_node  # Fallback to previous node if no close candidate found

    def fleet_state_callback(self, msg: FleetState):
        for robot in msg.robots:
            robot_name = robot.name
            if robot_name not in self.robot_names:
                continue

            # Determine if robot is currently busy
            task_id = getattr(robot, 'task_id', '')
            #self.get_logger().info(f"Robot {robot_name} task ID: {task_id}")
            is_busy = bool(task_id)
            self.robot_busy_status[robot_name] = is_busy
            # Robot is idle — update position and visited edges
            x = robot.location.x
            y = -1 * robot.location.y  # Flip Y 
            prev_node = self.robot_positions.get(robot_name)
            closest_node = self.find_nearest_node(x, y, prev_node)
            if closest_node is None:
                continue

            if prev_node and prev_node != closest_node:
                self.visited_edges.add((prev_node, closest_node))
                self.visited_edges.add((closest_node, prev_node))
                self.get_logger().info(
                    f"{robot_name} moved from {prev_node} to {closest_node} — marked edge visited."
                )

            self.robot_prev_positions[robot_name] = prev_node or closest_node
            self.robot_positions[robot_name] = closest_node
            self.visited_nodes.add(closest_node)
    
    #If robot is stuck at a goal, and same goal is continously being dispatched then automaticaaly add the goal's edges to visited edges.
    def edge_completion_stuck(self, goal_node):
        
        neighbors = list(self.G.neighbors(goal_node))
        for neighbor in neighbors:
            self.visited_edges.add((goal_node, neighbor))
            self.visited_edges.add((neighbor, goal_node))
        self.get_logger().info(f"Robot stuck at {goal_node}. Marked its edges as visited.")


    def planner_loop(self):
        if all_edges_visited(self.G, self.visited_edges):
            elapsed_time = time.time() - self.start_time
            minutes, seconds = divmod(int(elapsed_time), 60)
            self.get_logger().info(f"All edges visited! Task complete in {minutes}m {seconds}s.")
            return
    
        all_robot_positions = [pos for pos in self.robot_positions.values() if pos]
        for robot_name in self.robot_names:
            current_node = self.robot_positions.get(robot_name)
            if not current_node:
                self.get_logger().warn(f"No position for {robot_name} yet.")
                continue

            # Skip robot if it's currently busy with a task
            if self.robot_busy_status.get(robot_name, False):
                self.get_logger().info(f"{robot_name} is currently busy — skipping planning.")
                continue
            #TODO: Handle multiple stray edge goals
            # Try to cover stray edge near current location
            stray_goal = find_stray_edge_goal(self.G, current_node, self.visited_nodes, self.visited_edges, self.recent_dispatched_goals)
            if stray_goal:
                self.get_logger().info(f"Dispatching stray edge goal: {stray_goal}")
                self.dispatch_goal(stray_goal)
                self.recent_dispatched_goals.append(stray_goal)
                sleep(2)
                continue

            # Otherwise, compute best goal to maximize new edge coverage
            # TODO: SEEMS THERE IS AN ISSUE HERE WITH GOAL SELECTION. Perhaps narrow down candidates by checking unvisited nodes.
            candidates = [n for n in self.G.nodes]
            goal = select_best_goal(self.G, candidates, all_robot_positions, self.visited_edges, self.visited_nodes, self.recent_dispatched_goals)
            if goal is not None:
                if goal not in self.recent_dispatched_goals:
                    self.get_logger().info(f"Dispatched high-priority goal: {goal}")
                    self.dispatch_goal(goal)
                    self.recent_dispatched_goals.append(goal)
                    sleep(2)
                else: 
                    self.edge_completion_stuck(goal)
        self.schedule_next_planner_loop()


    def dispatch_goal(self, node_id):
        cmd = f"ros2 run rmf_demos_tasks dispatch_go_to_place -p {node_id} --use_sim_time"
        #self.get_logger().info(f"Dispatching goal to node {node_id}")
        try:
            subprocess.Popen(cmd, shell=True,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        except Exception as e:
            self.get_logger().error(f"Failed to dispatch goal to node {node_id}: {e}")
    
    #TODO: Make this function have dynamic number of input for multiple stray edge goals
    def dispatch_goal_multi(self, node_id_1, node_id_2):
        cmd = f"ros2 run rmf_demos_tasks dispatch_go_to_place -p {node_id_1} {node_id_2} --use_sim_time"
        self.get_logger().info(f"Dispatching goal to node {node_id_1} and {node_id_2}")
        try:
            subprocess.Popen(cmd, shell=True)
        except Exception as e:
            self.get_logger().error(f"Failed to dispatch goal to node {node_id_1} and {node_id_2}: {e}")


    def planner_loop_baseline(self):
        if all_edges_visited(self.G, self.visited_edges):
            elapsed_time = time.time() - self.start_time
            minutes, seconds = divmod(int(elapsed_time), 60)
            self.get_logger().info(f"All edges visited! Task complete in {minutes}m {seconds}s.")
            return
    
        all_robot_positions = [pos for pos in self.robot_positions.values() if pos]
        for robot_name in self.robot_names:
            current_node = self.robot_positions.get(robot_name)
            if not current_node:
                self.get_logger().warn(f"No position for {robot_name} yet.")
                continue

            # Skip robot if it's currently busy with a task
            if self.robot_busy_status.get(robot_name, False):
                self.get_logger().info(f"{robot_name} is currently busy — skipping planning.")
                continue
            
            #goal = select_frontier_goal(self.G, all_robot_positions, self.visited_nodes, self.visited_edges, self.recent_dispatched_goals)
            goal = select_random_goal(self.G, all_robot_positions, self.visited_nodes, self.visited_edges, self.recent_dispatched_goals)
            if goal is not None:
                self.get_logger().info(f"Dispatched goal: {goal}")
                self.dispatch_goal(goal)
                self.recent_dispatched_goals.append(goal)
                sleep(2)
        self.schedule_next_planner_loop()

        

def main(args=None):
    rclpy.init(args=args)
    node = EdgeCoveragePlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("Shutting down. Drawing visited edges...")
        draw_graph(node.G, node.visited_edges)
        #print("Visited edges:", node.visited_edges)
        print(node.G.edges)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
