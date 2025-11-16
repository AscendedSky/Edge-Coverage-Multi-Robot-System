import networkx as nx
import random
import pickle
import os

def generate_random_graph(num_nodes=30, loop_prob=0.1, area_size=350, seed=42):
    seed = random.seed(seed)
    G = nx.Graph()

    # Create the "spine" (main path)
    spine_length = max(5, num_nodes // 4)
    spine_nodes = list(range(spine_length))
    for i in range(spine_length - 1):
        G.add_edge(spine_nodes[i], spine_nodes[i + 1])

    current_node = spine_length
    for s_node in spine_nodes:
        # Add "rib" nodes (children of spine)
        num_ribs = random.randint(1, 3)
        for _ in range(num_ribs):
            if current_node >= num_nodes:
                break
            G.add_edge(s_node, current_node)
            # Add "hair" (children of rib) occasionally
            if random.random() < 0.5 and current_node + 1 < num_nodes:
                G.add_edge(current_node, current_node + 1)
                current_node += 1
            current_node += 1
        if current_node >= num_nodes:
            break

    # Randomly add loops
    possible_edges = [
        (u, v)
        for u in G.nodes
        for v in G.nodes
        if u < v and not G.has_edge(u, v) and abs(u - v) > 1
    ]
    for u, v in random.sample(possible_edges, min(int(len(G.nodes) * loop_prob), len(possible_edges))):
        G.add_edge(u, v)

    # Generate spring layout positions
    pos = nx.spring_layout(G, seed=seed)
    def normalize(value, min_val, max_val):
        return 20 + (value - min_val) / (max_val - min_val) * (area_size - 20)

    x_vals = [coord[0] for coord in pos.values()]
    y_vals = [coord[1] for coord in pos.values()]
    x_min, x_max = min(x_vals), max(x_vals)
    y_min, y_max = min(y_vals), max(y_vals)

    for node, (x, y) in pos.items():
        G.nodes[node]['x'] = round(normalize(x, x_min, x_max), 15)
        G.nodes[node]['y'] = round(normalize(y, y_min, y_max), 15)

    # Ensure isolated nodes are connected
    for node in G.nodes:
        if G.degree[node] == 0:
            x1, y1 = G.nodes[node]['x'], G.nodes[node]['y']
            distances = {
                other: ((x1 - G.nodes[other]['x']) ** 2 + (y1 - G.nodes[other]['y']) ** 2)
                for other in G.nodes if other != node
            }
            nearest = min(distances, key=distances.get)
            G.add_edge(node, nearest)
    
    for u, v in G.edges():
        x1, y1 = G.nodes[u]['x'], G.nodes[u]['y']
        x2, y2 = G.nodes[v]['x'], G.nodes[v]['y']
        dist = ((x1 - x2)**2 + (y1 - y2)**2)**0.5
        G[u][v]['weight'] = round(dist, 3)

    return G

def format_vertex(idx, x, y, name=""):
    if name:
        return f"      - [{x}, {y}, 0, \"{idx}\", {{is_charger: [4, true], is_parking_spot: [4, true], spawn_robot_name: [1, {name.split('_')[0]}], spawn_robot_type: [1, TinyRobot]}}]"
    return f"      - [{x}, {y}, 0, \"{idx}\"]"

def format_lane(u, v):
    return f'      - [{u}, {v}, {{bidirectional: [4, true], demo_mock_floor_name: [1, ""], demo_mock_lift_name: [1, ""], graph_idx: [2, 0], mutex: [1, ""], orientation: [1, ""], speed_limit: [3, 0]}}]'

def generate_vertices_and_lanes(G, robot_names):
    vertex_map = {}
    vertex_lines = []
    lane_lines = []
    robot_to_node_idx = {}

    # Find leaf nodes (degree 1)
    leaf_nodes = [node for node in G.nodes if G.degree[node] == 1]

    # Fallback if not enough leaf nodes
    if len(leaf_nodes) < len(robot_names):
        print(f"Only {len(leaf_nodes)} leaf nodes available for {len(robot_names)} robots.")
        available_nodes = list(G.nodes)
        random.shuffle(available_nodes)
        assigned_nodes = available_nodes[:len(robot_names)]
    else:
        assigned_nodes = random.sample(leaf_nodes, len(robot_names))

    # Map robot names to assigned charger nodes
    robot_to_node = dict(zip(robot_names, assigned_nodes))

    # Build vertex lines
    for idx, node in enumerate(G.nodes):
        x = G.nodes[node]['x']
        y = G.nodes[node]['y']
        name = ""
        for robot, charger_node in robot_to_node.items():
            if node == charger_node:
                name = f"{robot}_charger"
                G.nodes[node]['start_pos'] = robot
                robot_to_node_idx[robot] = idx  # store index here
        vertex_lines.append(format_vertex(idx, x, y, name))
        vertex_map[node] = idx

    for u, v in G.edges:
        u_idx = vertex_map[u]
        v_idx = vertex_map[v]
        lane_lines.append(format_lane(u_idx, v_idx))

    # Add the 4 corner vertices
    vertex_lines.append("      - [0, 0, 0, 0]")
    vertex_lines.append("      - [400, 0, 0, 0]")
    vertex_lines.append("      - [400, 400, 0, 0]")
    vertex_lines.append("      - [0, 400, 0, 0]")

    return vertex_lines, lane_lines, robot_to_node_idx

def save_rmf_yaml(yaml_text, filename="test_map_urop.building.yaml"):
    
    target_dir = os.path.expanduser("~/Documents/rmf_tests_ws/src/rmf_tests/rmf_tests_maps/maps/test_map_urop")
    os.makedirs(target_dir, exist_ok=True)

    # Construct the full file path
    full_path = os.path.join(target_dir, filename)
    with open(full_path, "w") as f:
        f.write(yaml_text.strip() + "\n")
    print(f"YAML saved: {filename}")

def save_graph_files(G, filename="rmf_graph.gpickle"):

    
    target_dir = os.path.expanduser("~/Documents/rmf_tests_ws/src/rmf_tests/rmf_tests_maps/src")
    os.makedirs(target_dir, exist_ok=True)
    # Construct the full file path
    full_path = os.path.join(target_dir, filename)
    with open(full_path, "wb") as f:
        pickle.dump(G, f)
    print(f"Graph saved: {filename}")

def save_config_yaml(yaml_text, filename="tinyRobot_config.yaml"):
    
    target_dir = os.path.expanduser("~/Documents/rmf_tests_ws/src/rmf_tests/rmf_tests/config/test_map_urop")
    os.makedirs(target_dir, exist_ok=True)

    # Construct the full file path
    full_path = os.path.join(target_dir, filename)
    with open(full_path, "w") as f:
        f.write(yaml_text.strip() + "\n")
    print(f"YAML saved: {filename}")

def main():
    robot_names = ["tinyRobot1", "tinyRobot2"]
    G = generate_random_graph()
    mean_edge_length = sum(data["weight"] for _, _, data in G.edges(data=True)) / len(G.edges)
    for u, v, data in G.edges(data=True):
        data["weight"] /= mean_edge_length
    vertices, lanes, charger_nodes = generate_vertices_and_lanes(G, robot_names)
    num_floor_nodes = len(vertices) - 4  # Exclude the origin and corner vertices
    floor_nodes = f"[{num_floor_nodes}, {num_floor_nodes + 1}, {num_floor_nodes + 2}, {num_floor_nodes + 3}]"
    yaml_text = f"""
coordinate_system: reference_image
crowd_sim:
  agent_groups:
    - {{agents_name: [tinyRobot1, tinyRobot2], agents_number: 2, group_id: 0, profile_selector: external_agent, state_selector: external_static, x: 0, y: 0}}
  agent_profiles:
    - {{ORCA_tau: 1, ORCA_tauObst: 0.40000000000000002, class: 1, max_accel: 0, max_angle_vel: 0, max_neighbors: 10, max_speed: 0, name: external_agent, neighbor_dist: 5, obstacle_set: 1, pref_speed: 0, r: 0.25}}
  enable: 0
  goal_sets: []
  model_types: []
  obstacle_set: {{class: 1, file_name: L1_navmesh.nav, type: nav_mesh}}
  states:
    - {{final: 1, goal_set: -1, name: external_static, navmesh_file_name: ""}}
  transitions: []
  update_time_step: 0.10000000000000001
graphs: {{}}
levels:
  L1:
    elevation: 0
    floors:
      - parameters: {{ceiling_scale: [3, 1], ceiling_texture: [1, blue_linoleum], indoor: [2, 0], texture_name: [1, blue_linoleum], texture_rotation: [3, 0], texture_scale: [3, 1]}}
        vertices: {floor_nodes}
    lanes:
{chr(10).join(lanes)}
    layers: {{}}
    measurements:
        - [31, 32, {{distance: [3, 10]}}]
        - [31, 30, {{distance: [3, 10]}}]
    vertices:
{chr(10).join(vertices)}
    x_meters: 20
    y_meters: 20
lifts: {{}}
name: test_map_urop
"""
    config_yaml = f"""
# FLEET CONFIG =================================================================
# RMF Fleet parameters

rmf_fleet:
  name: "tinyRobot"
  limits:
    linear: [2.5, 1.75] # velocity, acceleration
    angular: [1.0, 2.0] # velocity, acceleration
  profile: # Robot profile is modelled as a circle
    footprint: 0.3 # radius in m
    vicinity: 0.5 # radius in m
  reversible: True # whether robots in this fleet can reverse
  battery_system:
    voltage: 12.0 # V
    capacity: 24.0 # Ahr
    charging_current: 5.0 # A
  mechanical_system:
    mass: 5.0 # kg
    moment_of_inertia: 2.0 #kgm^2
    friction_coefficient: 0.22
  ambient_system:
    power: 20.0 # W
  tool_system:
    power: 0.0 # W
  recharge_threshold: 0.10 # Battery level below which robots in this fleet will not operate
  recharge_soc: 1.0 # Battery level to which robots in this fleet should be charged up to during recharging tasks
  publish_fleet_state: 10.0 # Publish frequency for fleet state, ensure that it is same as robot_state_update_frequency
  account_for_battery_drain: True
  task_capabilities: # Specify the types of RMF Tasks that robots in this fleet are capable of performing
    loop: True
    delivery: True
  actions: ["teleop"]
  finishing_request: "nothing" # [park, charge, nothing]
  responsive_wait: True # Should responsive wait be on/off for the whole fleet by default? False if not specified.
  reassign_task_interval: 120 # seconds, specify how often a task reassignment should be triggered in the fleet
  robots:
    tinyRobot1:
        charger: "{charger_nodes['tinyRobot1']}"
        responsive_wait: False # Should responsive wait be on/off for this specific robot? Overrides the fleet-wide setting.
    tinyRobot2:
        charger: "{charger_nodes['tinyRobot2']}"
        responsive_wait: False
        # No mention of responsive_wait means the fleet-wide setting will be used

fleet_manager:
  ip: "127.0.0.1"
  port: 22011
  user: "some_user"
  password: "some_password"

"""
    save_rmf_yaml(yaml_text)
    save_graph_files(G)
    save_config_yaml(config_yaml)
    if nx.check_planarity(G):
        print("The generated graph is planar.")

if __name__ == "__main__":
    main()
