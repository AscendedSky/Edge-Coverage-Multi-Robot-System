import yaml
import networkx as nx
import math
import os
import pickle
import matplotlib.pyplot as plt

def load_traffic_editor_yaml(filepath):
    with open(filepath, 'r') as file:
        data = yaml.safe_load(file)
    return data

def build_graph_from_yaml(yaml_data, level_name="L1"):
    G = nx.Graph()
    level = yaml_data["levels"][level_name]
    vertex_list = level["vertices"]
    lane_list = level["lanes"]

    used_vertices = set()
    for lane in lane_list:
        start, end, _ = lane
        used_vertices.add(start)
        used_vertices.add(end)
    # Step 1: Add nodes with positions
    for idx in used_vertices:
        x, y = vertex_list[idx][0], vertex_list[idx][1]
        G.add_node(idx, x=x, y=-y)
    
    # Step 2: Add edges with weight (distance)
    for lane in lane_list:
        start, end, prop = lane
        x1, y1 = G.nodes[start]['x'], G.nodes[start]['y']
        x2, y2 = G.nodes[end]['x'], G.nodes[end]['y']
        distance = math.hypot(x2 - x1, y2 - y1)
        G.add_edge(start, end, weight=round(distance, 3))
    
    return G

def draw_graph(G):
    pos = {node: (G.nodes[node]['x'], G.nodes[node]['y']) for node in G.nodes}
    nx.draw(G, pos, with_labels=True, node_color='lightblue', node_size=500)
    plt.show()
# === Usage ===
if __name__ == "__main__":
    source_dir = os.path.expanduser("~/Documents/ff_tests_ws/src/ff_tests_maps/maps/test_map_E2A/test_map_E2A.building.yaml")
    yaml_data = load_traffic_editor_yaml(source_dir)
    G = build_graph_from_yaml(yaml_data)
    

    print(f"Graph converted with {len(G.nodes)} nodes and {len(G.edges)} edges.")
    draw_graph(G)
    #with open("reconstructed_graph.gpickle", "wb") as f:
        #pickle.dump(G, f)