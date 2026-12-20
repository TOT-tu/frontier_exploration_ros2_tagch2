"""Convert the nine nearest archived 87023 snapshots for offline Explorer tests."""
import gzip
import json
from array import array
from pathlib import Path
import sys


def prepare(source, target):
    target.mkdir(parents=True, exist_ok=False)
    tf = source / 'runs/B2O_87023/episode/metrics/full_map_artifacts/numeric_tf_samples.json'
    info = json.loads(tf.read_text())
    assert info['run_id'] == 'CH2_FORMAL_ORIGINAL_MRTSP_S2_87023'
    # Stationary approximation, not a TF lookup at each rejected dispatch.
    sample = info['samples']['cleanup_final']
    transform = sample['map_to_odom']
    base = sample['odom_to_base']
    assert sample['status'] == 'PASS' and transform['rotation_xyzw'] == [0, 0, 0, 1]
    index = 0
    with (target / 'cases').open('w') as cases:
        print(*transform['translation_xyz'][:2], *base['translation_xyz'][:2],
              *base['rotation_xyzw'][2:], file=cases)
        for section in ('early', 'middle', 'late'):
            with gzip.open(source / (section + '.jsonl.gz')) as stream:
                for row in stream:
                    observation = json.loads(row)
                    for key, frame in (('/map', 'map'), ('/global_costmap/costmap', 'map'),
                                       ('/local_costmap/costmap', 'odom')):
                        grid = observation[key]
                        assert grid['frame'] == frame and grid['qw'] == 1
                        assert len(grid['data']) == grid['width'] * grid['height']
                        print(index, frame, *(grid[k] for k in
                              ('stamp', 'width', 'height', 'res', 'x', 'y')), file=cases)
                        (target / str(index)).write_bytes(array('b', grid['data']).tobytes())
                        index += 1
    assert index == 27


if __name__ == '__main__':
    prepare(*map(Path, sys.argv[1:]))
