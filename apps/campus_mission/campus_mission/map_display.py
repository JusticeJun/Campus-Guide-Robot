"""Presentation layer in the occupancy map's pixel frame; never planning data."""
import hashlib
import io
import math

import numpy as np
from PIL import Image, ImageDraw
import yaml


def build_display(catalog):
    # Classes retain their actual meaning: unknown is never rendered as pavement.
    palette = np.array([[242, 239, 230], [200, 211, 218], [48, 79, 91]], dtype=np.uint8)
    classes = np.where(catalog.occupancy > 0, 2,
                       np.where(catalog.occupancy < 0, 1, 0)).astype(np.uint8)
    picture = Image.fromarray(palette[classes], 'RGB')
    labels, regions, warning, rotation, attribution = [], [], '', 0, ''
    style, title = 'occupancy', ''
    filename = catalog.map_yaml.parent / 'display.yaml'
    if filename.exists():
        try:
            data = yaml.safe_load(filename.read_text())
            if data.get('map_fingerprint') != catalog.fingerprint or data.get('frame_id') != 'map':
                raise ValueError('지도 변경 후 배경·장소 라벨의 정합을 확인해 주세요.')
            rotation = data.get('rotation_deg', 0)
            if rotation not in (0, -90):
                raise ValueError('지원하지 않는 지도 표시 회전입니다.')
            attribution = str(data.get('attribution', ''))[:300]
            style = data.get('style', 'occupancy')
            if style not in ('occupancy', 'schematic'):
                raise ValueError('지원하지 않는 지도 스타일입니다.')
            title = str(data.get('title', ''))[:80]
            if data.get('image'):
                path = (filename.parent / data['image']).resolve()
                if not path.is_relative_to(filename.parent.resolve()):
                    raise ValueError('표시용 배경은 지도 폴더 안에 있어야 합니다.')
                with Image.open(path) as custom:
                    if custom.size != catalog.image.size:
                        raise ValueError('표시용 배경과 지도 크기가 다릅니다.')
                    picture = custom.convert('RGB')
            for region in data.get('regions', []):
                kind = region.get('kind')
                color = {'building': '#a8bdc8', 'parking': '#c5cce3',
                         'plaza': '#f8f5eb', 'walkway': '#fcfcf8',
                         'island': '#cbdcc5', 'rotary': '#e5e7dc',
                         'gray_plaza': '#d9dfdd', 'planter': '#b3c7a3',
                         'landscape_obstacle': '#a8bc92',
                         'context_building': '#d6e2e9', 'entrance': '#b48b60'}.get(kind)
                if not color:
                    raise ValueError('지원하지 않는 지도 영역입니다.')
                points, world_points = [], []
                for x, y in region['points']:
                    x, y = float(x), float(y)
                    if not all(map(math.isfinite, (x, y))):
                        raise ValueError('지도 영역 좌표가 올바르지 않습니다.')
                    world_points.append([x, y])
                    dx, dy = x-catalog.origin[0], y-catalog.origin[1]
                    a = catalog.origin[2]
                    points.append(((math.cos(a)*dx+math.sin(a)*dy)/catalog.resolution-.5,
                                   catalog.height-.5-(-math.sin(a)*dx+math.cos(a)*dy)/catalog.resolution))
                if len(points) < 3:
                    raise ValueError('지도 영역은 세 점 이상이어야 합니다.')
                regions.append({'kind': kind, 'points': world_points})
                if style == 'schematic':
                    # Native SVG in the client draws these world-anchored shapes.
                    # PNG remains an occupancy fallback, never planner input.
                    continue
                mask = Image.new('L', picture.size)
                ImageDraw.Draw(mask).polygon(points, fill=255)
                # A referenced building/parking footprint decorates only unknown;
                # measured free space and obstacles retain their occupancy color.
                coverage = np.asarray(mask).copy()
                coverage[catalog.occupancy >= 0] = 0
                picture.paste(color, mask=Image.fromarray(coverage))
            for row in data.get('labels', []):
                name, x, y = str(row['name']), float(row['x']), float(row['y'])
                if not name.strip() or len(name) > 80 or not all(map(math.isfinite, (x, y))):
                    raise ValueError('장소 라벨이 올바르지 않습니다.')
                labels.append({'name': name, 'x': x, 'y': y,
                               'kind': str(row.get('kind', 'landmark'))[:30],
                               'code': str(row.get('code', ''))[:12]})
        except (OSError, ValueError, KeyError, TypeError, AttributeError, yaml.YAMLError) as exc:
            # Invalid presentation metadata must not disable navigation or use stale labels.
            picture = Image.fromarray(palette[classes], 'RGB')
            labels = []
            regions = []
            style, title = 'occupancy', ''
            rotation = 0
            attribution = ''
            warning = str(exc)
    buf = io.BytesIO()
    picture.save(buf, format='PNG')
    png = buf.getvalue()
    return png, {'revision': hashlib.sha256(png + repr((labels, regions, rotation, style, title)).encode()).hexdigest(),
                 'style': style, 'title': title, 'regions': regions,
                 'rotation_deg': rotation,
                 'attribution': attribution,
                 'labels': labels, 'warning': warning,
                 'legend': {'free': '#f2efe6', 'unknown': '#c8d3da', 'occupied': '#304f5b'}}
