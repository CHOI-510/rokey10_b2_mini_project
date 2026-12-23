from pathlib import Path
import yaml

def load(path):
    p=Path(path).expanduser()
    if not p.is_file():
        raise FileNotFoundError(f"Missing config: {p}")
    with p.open() as f:
        return yaml.safe_load(f)

def node_config(node):
    return load(node.declare_parameter("config_file", "").value)

def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9

def now(node):
    return node.get_clock().now().nanoseconds * 1e-9
