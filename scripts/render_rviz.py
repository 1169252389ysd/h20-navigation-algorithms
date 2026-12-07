#!/usr/bin/env python3
"""Resolve repository-relative URDF files in an RViz template."""
import sys
from pathlib import Path
import yaml

def render(template, output):
    root = Path(__file__).resolve().parents[1]
    data = yaml.safe_load(Path(template).read_text())
    for display in data['Visualization Manager']['Displays']:
        value = display.get('Description File')
        if value:
            path = root / value
            if not path.is_file():
                raise FileNotFoundError(path)
            display['Description File'] = str(path)
    Path(output).parent.mkdir(parents=True, exist_ok=True)
    Path(output).write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False))
    return str(output)

if __name__ == '__main__':
    print(render(*sys.argv[1:]))
