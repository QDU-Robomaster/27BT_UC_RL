"""Read-only geometry helpers mirroring strategy_sim/hrl_training/geometry.py.

Kept dependency-free (no PyYAML at runtime) so the deployment inference nodes
can classify ally regions exactly like the training-side goal contract.
"""
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def _inside(polygon, x, y):
    inside = False
    for first, second in zip(polygon, polygon[1:] + polygon[:1]):
        x1, y1 = first
        x2, y2 = second
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


class RegionMap:
    def __init__(self, path=ROOT / 'config/geometry/rmuc2027-region-partition.yaml'):
        data = _load_region_yaml(Path(path))
        self.names = {item['name']: item['id'] for item in data['regions']}
        self.layers = sorted(data['coverage_layers'], key=lambda item: item['order'])

    def classify(self, x, y, own_faction=1):
        if own_faction not in (1, 2):
            raise ValueError('unknown faction')
        region = None
        for layer in self.layers:
            for polygon in layer['polygons']:
                if _inside(polygon, x, y):
                    region = self.names[layer['region']]
                mirrored = [(28.0 - px, 15.0 - py) for px, py in polygon]
                if _inside(mirrored, x, y):
                    region = self.names[layer['mirror_region']]
        if own_faction == 2:
            region = {0: 3, 1: 4, 2: 2, 3: 0, 4: 1}.get(region, region)
        return -1 if region is None else region


def load_points(path=ROOT / 'config/geometry/points.yaml'):
    points = {}
    for line in Path(path).read_text(encoding='utf-8').splitlines():
        line = line.strip()
        if not line.startswith('- {'):
            continue
        body = line[3:-1]
        values = {}
        parts = []
        depth = 0
        current = []
        for char in body:
            if char == '[':
                depth += 1
            elif char == ']':
                depth -= 1
            if char == ',' and depth == 0:
                parts.append(''.join(current))
                current = []
            else:
                current.append(char)
        parts.append(''.join(current))
        for item in parts:
            key, value = item.strip().split(':', 1)
            if key in ('id', 'x', 'y'):
                values[key] = float(value) if key != 'id' else int(value)
            elif key == 'region':
                values[key] = value.strip()
        points[values['id']] = values
    return points


def _load_region_yaml(path):
    """Parse the fixed, public region partition without a runtime YAML dependency."""
    lines = Path(path).read_text(encoding='utf-8').splitlines()
    regions = []
    layers = []
    current_layer = None
    current_polygon = None
    in_layers = False
    for raw in lines:
        line = raw.rstrip()
        stripped = line.strip()
        if stripped == 'regions:':
            in_layers = False
            continue
        if stripped == 'coverage_layers:':
            in_layers = True
            continue
        if not in_layers:
            if stripped.startswith('- id:'):
                regions.append({'id': int(stripped.split(':', 1)[1])})
            elif regions and stripped.startswith('name:'):
                regions[-1]['name'] = stripped.split(':', 1)[1].strip()
            continue
        indent = len(line) - len(line.lstrip(' '))
        if stripped.startswith('- order:'):
            current_layer = {'order': int(stripped.split(':', 1)[1]), 'polygons': []}
            layers.append(current_layer)
            current_polygon = None
        elif current_layer is not None and stripped.startswith('region:'):
            current_layer['region'] = stripped.split(':', 1)[1].strip()
        elif current_layer is not None and stripped.startswith('mirror_region:'):
            current_layer['mirror_region'] = stripped.split(':', 1)[1].strip()
        elif current_layer is not None and stripped == 'polygons:':
            current_polygon = None
        elif current_layer is not None and indent == 2 and stripped.startswith('- - - '):
            current_polygon = [[float(stripped[6:].strip())]]
            current_layer['polygons'].append(current_polygon)
        elif current_polygon is not None and indent == 4 and stripped.startswith('- - '):
            current_polygon.append([float(stripped[4:].strip())])
        elif current_polygon is not None and indent == 6 and stripped.startswith('- '):
            current_polygon[-1].append(float(stripped[2:].strip()))
    if len(regions) != 5 or not layers:
        raise ValueError('invalid region partition')
    return {'regions': regions, 'coverage_layers': layers}
