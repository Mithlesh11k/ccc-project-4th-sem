from flask import Flask, render_template, request, jsonify
import heapq
import math
import time

app = Flask(__name__)

# ─────────────────────────────────────────────
# Graph definition (adjacency list with weights)
# ─────────────────────────────────────────────
DEFAULT_GRAPH = {
    "A": {"B": 4, "C": 2},
    "B": {"A": 4, "C": 1, "D": 5},
    "C": {"A": 2, "B": 1, "D": 8, "E": 10},
    "D": {"B": 5, "C": 8, "E": 2, "F": 6},
    "E": {"C": 10, "D": 2, "F": 3},
    "F": {"D": 6, "E": 3}
}

NODE_POSITIONS = {
    "A": (100, 250),
    "B": (250, 120),
    "C": (250, 380),
    "D": (450, 250),
    "E": (600, 380),
    "F": (750, 250)
}

# ─────────────────────────────────────────────
# Heuristic for Greedy Best-First & A* (straight-line distance)
# ─────────────────────────────────────────────
def heuristic(node, goal, positions):
    x1, y1 = positions[node]
    x2, y2 = positions[goal]
    return math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2) / 100

# ─────────────────────────────────────────────
# ALGORITHMS (Now implemented in C - algorithms.c)
# ─────────────────────────────────────────────

# ─────────────────────────────────────────────
# ROUTES
# ─────────────────────────────────────────────
@app.route('/')
def index():
    return render_template('index.html',
                           nodes=list(DEFAULT_GRAPH.keys()),
                           positions=NODE_POSITIONS)

@app.route('/run', methods=['POST'])
def run():
    data = request.json
    start = data.get('start', 'A')
    end = data.get('end', 'F')

    if start not in DEFAULT_GRAPH or end not in DEFAULT_GRAPH:
        return jsonify({"error": "Invalid nodes"}), 400
    if start == end:
        return jsonify({"error": "Start and end must differ"}), 400

    import subprocess
    import json
    import os

    exe_path = os.path.join(os.path.dirname(__file__), 'algorithms.exe')
    
    try:
        # Run the C executable
        process = subprocess.run([exe_path, start, end], capture_output=True, text=True, check=True)
        algo_results = json.loads(process.stdout)
    except Exception as e:
        return jsonify({"error": f"Failed to run C algorithms: {str(e)}"}), 500

    results = {
        "dijkstra": algo_results.get("dijkstra"),
        "greedy": algo_results.get("greedy"),
        "dp": algo_results.get("dp"),
        "graph": DEFAULT_GRAPH,
        "positions": NODE_POSITIONS,
        "start": start,
        "end": end
    }
    return jsonify(sanitize(results))


def sanitize(obj):
    """Recursively replace float inf with 99999 for JSON safety."""
    if isinstance(obj, dict):
        return {k: sanitize(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [sanitize(v) for v in obj]
    if isinstance(obj, float) and (obj == float('inf') or obj == float('-inf')):
        return 99999
    return obj

if __name__ == '__main__':
    app.run(debug=True, port=5050)
