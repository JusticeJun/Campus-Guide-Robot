"""Create the Nav2 behavior tree for a reviewed observation mission."""
import hashlib
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET


def observation_tree(source, data_dir, *, through, transit_suffix, precise_transit):
    root = ET.parse(source)
    followers = root.findall('.//FollowPath')
    if not followers:
        raise RuntimeError('현재 행동트리에서 FollowPath를 찾지 못했습니다.')
    for node in followers:
        node.set('goal_checker_id', 'observation_goal_checker')
    if through:
        for node in root.findall('.//RemovePassedGoals'):node.set('radius','0.35')
        if transit_suffix is not None:
            from .path_motion import MAX_APPROACH_REVERSE_M
            passage = root.find('.//Sequence[@name="TrackWaypointPassage"]')
            searches = [seq for seq in root.iter('Sequence') if seq.find('ComputePathThroughPoses') is not None]
            if passage is None or not searches:
                raise RuntimeError('현재 행동트리에서 접근 경유점과 재계획 검사를 적용할 수 없습니다.')
            # A short reverse waypoint can start inside the loose transit
            # radius. Use the observation tree's 0.35 m passage check.
            if not precise_transit:
                passage.insert(list(passage).index(passage.find('RemovePassedGoals')),
                               ET.Element('TrimTransitGuides', goals='{goals}', suffix=str(transit_suffix)))
            # A reviewed survey path can be reused while the remaining
            # goals, robot tracking, and live costmap are still valid.
            for seq in root.iter('Sequence'):
                if seq.find('PathGoalsMatch') is None or seq.find('PathTracksRobot') is None or seq.find('IsPathValid') is None:
                    continue
                for inverter in seq.findall('Inverter'):
                    if inverter.find('PathExpiringTimer') is not None:
                        seq.remove(inverter)
            for seq in searches:
                action = seq.find('ComputePathThroughPoses')
                seq.insert(list(seq).index(action)+1, ET.Element('CheckTransitReverse',
                    goals=action.get('goals'), path=action.get('path'), suffix=str(transit_suffix),
                    limit=str(MAX_APPROACH_REVERSE_M)))
    # Nav2 caches the loaded tree by filename between consecutive goals.
    tree_bytes = ET.tostring(root.getroot(), encoding='utf-8')
    prefix = 'observation_through_bt' if through else 'observation_bt'
    digest = hashlib.sha256(tree_bytes).hexdigest()[:16]
    path = Path(data_dir) / f'{prefix}_{digest}.xml'
    if not path.exists() or path.read_bytes() != tree_bytes:
        # Two goals can prepare the same content-addressed file concurrently.
        # Publish only complete XML so Nav2 never opens a partially written tree.
        with TemporaryDirectory(dir=path.parent) as staging:
            temporary = Path(staging) / path.name
            temporary.write_bytes(tree_bytes)
            temporary.replace(path)
    return str(path)

