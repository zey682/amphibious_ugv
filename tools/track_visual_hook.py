"""Attach the visual-only track articulation plugin to an existing SDF model."""
from pathlib import Path
import argparse
import xml.etree.ElementTree as ET


def add_track_visual_plugin(model, scale=1.0):
    for previous in list(model.findall('plugin')):
        if previous.get('name') == 'amphibious::TrackVisualSystem':
            model.remove(previous)
    plugin = ET.SubElement(model, 'plugin', name='amphibious::TrackVisualSystem', filename='libamphibious_track_visual.so')
    # Radius .176 plus the grouser outer thickness .024 matches the .20m
    # physical contact radius. All dimensions scale with the track link.
    for key, value in [('scale', scale), ('half_straight_length', .60), ('path_radius', .176),
                       ('track_width', .18), ('pad_count', 36), ('update_rate', 25),
                       ('replace_track_visuals', 'true')]:
        ET.SubElement(plugin, key).text = str(value)
    return plugin


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--model', default='amphibious')
    p.add_argument('--scale', type=float, default=1.0)
    a = p.parse_args()
    tree = ET.parse(a.input)
    model = tree.getroot().find("world/model[@name='" + a.model + "']")
    if model is None:
        raise SystemExit('Model not found: ' + a.model)
    add_track_visual_plugin(model, a.scale)
    ET.indent(tree, space='  ')
    tree.write(a.output, encoding='unicode')
    print(Path(a.output).resolve())
