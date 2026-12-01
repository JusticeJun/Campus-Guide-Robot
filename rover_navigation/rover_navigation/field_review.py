"""Read a completed field session offline. Never connects to ROS or the vehicle."""
import argparse
import json
from pathlib import Path


def review(session):
    session = Path(session)
    summary = {'session': str(session), 'samples': 0, 'duration_s': 0.,
               'state_changes': [], 'stops_over_2s': [], 'max_trace_gap_s': 0.,
               'trace_dropped': 0, 'trace_errors': [], 'camera_frames': 0,
               'topic_samples': {}, 'warnings': [], 'interpretation':
               'Stops may be intentional. Odometry is an estimate, not ground truth.'}
    first = previous = stop_start = None
    last_reason = None
    stop_reason = None
    for path in sorted((session/'trace').glob('trace.*.jsonl')):
        for line in path.open():
            try:
                record = json.loads(line)
            except ValueError:
                summary['warnings'].append(f'Incomplete JSON record: {path.name}')
                continue
            summary['trace_dropped'] = max(
                summary['trace_dropped'], record.get('logging_dropped', 0)
            )
            samples = record.get('samples')
            if samples is None:
                continue
            now = record['time_ns']/1e9
            summary['samples'] += 1
            if first is None:
                first = now
            if previous is not None:
                summary['max_trace_gap_s'] = max(summary['max_trace_gap_s'], now-previous)
            previous = now
            for topic, data in samples.items():
                if data is not None:
                    counts = summary['topic_samples'].setdefault(
                        topic, {'received': 0, 'max_receipt_age_s': 0.})
                    counts['received'] += 1
                    counts['max_receipt_age_s'] = max(
                        counts['max_receipt_age_s'], data['rx_age_s']
                    )
            reason = (samples.get('/navigation/status') or {}).get('status')
            if reason != last_reason:
                summary['state_changes'].append({'time_s': now, 'reason': reason})
                last_reason = reason
            active = any(
                g['status'] in (1, 2, 3)
                for topic in (
                    '/navigate_to_pose/_action/status',
                    '/navigate_through_poses/_action/status',
                )
                for g in (samples.get(topic) or {}).get('goals', [])
            )
            odom = samples.get('/odom') or {}
            stopped = active and odom.get('rx_age_s', 99) < 1. and abs(odom.get('vx', 99)) < .03
            if stopped and stop_start is None:
                stop_start, stop_reason = now, reason
            elif not stopped and stop_start is not None:
                if now-stop_start >= 2.:
                    summary['stops_over_2s'].append(
                        {
                            'start_s': stop_start,
                            'duration_s': now - stop_start,
                            'reason_at_start': stop_reason,
                        }
                    )
                stop_start = None
    if stop_start is not None and previous-stop_start >= 2.:
        summary['stops_over_2s'].append({'start_s': stop_start, 'duration_s': previous-stop_start,
                                        'reason_at_start': stop_reason, 'open_at_trace_end': True})
    summary['duration_s'] = 0. if first is None else previous-first
    summary['camera_frames'] = len(list((session/'camera').glob('*.jpg')))
    for path in (session/'trace').glob('*.error.json'):
        summary['trace_errors'].append(json.loads(path.read_text()))
    bag_status = session/'bag_status.json'
    summary['bag'] = json.loads(bag_status.read_text()) if bag_status.exists() else None
    if not summary['samples']:
        summary['warnings'].append('No trace samples recorded')
    if summary['trace_dropped'] or summary['trace_errors'] or summary['max_trace_gap_s'] > 1.:
        summary['warnings'].append('Trace is incomplete; consult bag and service logs')
    metadata = session/'bag/metadata.yaml'
    if metadata.is_file():
        import yaml
        info = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
        summary['bag_topics'] = {t['topic_metadata']['name']: t['message_count']
                                 for t in info.get('topics_with_message_count', [])}
        for name in ('/scan_front', '/odom', '/tf', '/cmd_vel_vehicle'):
            if not summary['bag_topics'].get(name):
                summary['warnings'].append(f'Missing required bag topic: {name}')
    else:
        summary['warnings'].append('Bag metadata missing: recording absent or interrupted')
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    args = parser.parse_args()
    print(json.dumps(review(args.session), indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
