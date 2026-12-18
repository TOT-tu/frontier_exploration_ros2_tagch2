"""Feed archived observer samples to the production progress detector via stdin."""
import json
import re
import sys
from pathlib import Path

episode = Path(sys.argv[1])
nav = episode / 'nav_diagnostic'
goals = dict(re.findall(r'dispatch_id=(\d+) NavigateToPose goal accepted goal_uuid=(\w+)',
                        (episode / 'frontier_explorer.log').read_text()))
assert len(goals) == 10
events = []
for file in ('odom_pose', 'navigate_feedback'):
    for raw in (nav / (file + '.jsonl')).read_text().splitlines():
        row = json.loads(raw)
        if row['record_validity'] == 'VALID':
            events.append(row)
odom = None
for event in sorted(events, key=lambda v: v['receive_monotonic_ns']):
    if event['record_type'] == 'ODOMETRY':
        odom = event
    elif odom:
        index = next(i for i, uuid in goals.items() if uuid == event['goal_uuid'])
        v, o = event['payload'], odom['payload']
        print(index, event['latest_clock_ns'], v['distance_remaining'], odom['header_stamp_ns'],
              o['position']['x'], o['position']['y'], o['yaw_rad'], v['number_of_recoveries'])
