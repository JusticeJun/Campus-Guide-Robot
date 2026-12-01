"""Separate useful mission knowledge from incidental objects in source imagery.

Raw image/model evidence is retained for traceability, never promoted merely
because a detector found a box. New categories can be reviewed without changing
the geometry schema. Traversability still comes from occupancy, not this list.
"""
import re

EXCLUDED = {
    'manhole', 'manhole_cover', 'drain', 'drain_cover', 'drainage_grate',
    'tree', 'plant', 'vegetation', 'grass', 'streetlight', 'street_light',
    'lamp_post', 'column', 'pillar', 'window', 'outdoor_parasol', 'parasol',
    'person', 'people', 'car', 'vehicle', 'bicycle', 'motorcycle',
    'fixed_outdoor_amenity', 'fixed_outdoor_amenities', 'other', 'object',
}
USEFUL = {
    'building', 'cafe', 'shop', 'landmark', 'plaza', 'entrance', 'door', 'gate',
    'parking', 'parking_area', 'parking_space', 'parking_section', 'bicycle_parking',
    'bench', 'table', 'seating', 'smoking_area', 'vending_machine',
    'bin', 'recycling_station', 'toilet', 'drinking_fountain', 'bus_stop',
    'shelter', 'charging_station', 'fire_equipment', 'parcel_locker',
    'sign', 'shop_sign', 'wayfinding_sign', 'notice_board', 'information_display',
    'outdoor_kiosk', 'stairs', 'ramp', 'walkway', 'crosswalk', 'boundary',
    'barrier', 'bollard', 'railing', 'curb_cut', 'planter',
}


def discovery_state(kind):
    if kind in EXCLUDED:
        return 'irrelevant'
    return 'proposed' if kind in USEFUL else 'relevance_pending'


def mission_relevant(feature):
    if feature.status == 'rejected' or feature.kind in EXCLUDED:
        return False
    # Numbered illustration fragments are not named real-world facilities.
    # Keep their original evidence but do not send them to the LLM as places.
    if (feature.evidence and all(e.method == 'display_prior' for e in feature.evidence)
            and re.fullmatch(r'(?:광장 구역|통로|화단|출입구) \d+', feature.name)):
        return False
    return True
