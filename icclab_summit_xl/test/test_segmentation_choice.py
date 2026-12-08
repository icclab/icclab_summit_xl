"""Several hits for one prompt: the remote segmentation node offers the distinct ones for a choice.

Runs with ROS 2 sourced (rclpy, cv_bridge, open3d), no SAM3 server: requests.post is faked.
    python3 -m pytest icclab_summit_xl/test/test_segmentation_choice.py
"""
import importlib.util
import json
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest
import rclpy

SCRIPT = Path(__file__).parents[1] / 'scripts' / 'segmentation_node_remote.py'
spec = importlib.util.spec_from_file_location('segmentation_node_remote', SCRIPT)
seg = importlib.util.module_from_spec(spec)
spec.loader.exec_module(seg)


def box(x0, x1, h=90, w=160):
    m = np.zeros((h, w), dtype=bool)
    m[30:60, x0:x1] = True
    return m


# --- candidates() --------------------------------------------------------------------------------

def test_two_boxes_apart_are_two_candidates_with_side_and_distance():
    depth = np.full((90, 160), 2100, dtype=np.uint16)  # millimetres
    depth[:, :80] = 1400
    c = seg.candidates([box(10, 40), box(120, 150)], [0.9, 0.8], depth)
    assert [(x['index'], x['side'], x['distance_m']) for x in c] == [(0, 'left', 1.4), (1, 'right', 2.1)]


def test_best_score_first_whatever_the_server_order():
    c = seg.candidates([box(10, 40), box(120, 150)], [0.6, 0.9])
    assert [x['index'] for x in c] == [1, 0]


def test_weak_hit_is_no_alternative():
    assert len(seg.candidates([box(10, 40), box(120, 150)], [0.9, 0.3])) == 1


def test_same_object_twice_is_one_candidate():
    assert len(seg.candidates([box(10, 40), box(12, 42)], [0.9, 0.85])) == 1


def test_float_depth_is_metres_and_missing_depth_gives_none():
    depth = np.full((90, 160), 1.25, dtype=np.float32)
    depth[:, 100:] = np.nan
    c = seg.candidates([box(10, 40), box(120, 150)], [0.9, 0.8], depth)
    assert [x['distance_m'] for x in c] == [1.25, None]


K = [[100.0, 0.0, 80.0], [0.0, 100.0, 45.0], [0.0, 0.0, 1.0]]  # fx, fy, cx, cy for the 160 x 90 test image


def test_centre_in_camera_frame():
    depth = np.full((90, 160), 2000, dtype=np.uint16)
    (c,) = seg.candidates([box(10, 40)], [0.9], depth, K)
    assert c['xyz'] == [round((24.5 - 80) * 2.0 / 100, 3), round((44.5 - 45) * 2.0 / 100, 3), 2.0]


def test_same_place_twice_is_one_candidate():  # box and lid: masks apart in the image, centres close in space
    depth = np.full((90, 160), 2000, dtype=np.uint16)
    a, b = box(60, 70), box(66, 76)  # IoU 0.25, centres 0.12 m apart at 2 m
    assert len(seg.candidates([a, b], [0.9, 0.85], depth, K)) == 1


def test_far_hit_is_no_alternative():
    depth = np.full((90, 160), 1400, dtype=np.uint16)
    depth[:, 100:] = 5400
    c = seg.candidates([box(10, 40), box(120, 150)], [0.9, 0.85], depth, K)
    assert [x['distance_m'] for x in c] == [1.4]


def test_hit_at_six_tenths_is_still_an_alternative_below_is_not():
    assert len(seg.candidates([box(10, 40), box(120, 150)], [1.0, 0.6])) == 2
    assert len(seg.candidates([box(10, 40), box(120, 150)], [1.0, 0.54])) == 1


# --- the node: prompt -> MULTIPLE -> choice -> SUCCESS ---------------------------------------------

@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(seg.requests, 'get', Mock(side_effect=seg.requests.exceptions.ConnectionError()))
    rclpy.init()
    n = seg.RemoteSegmentationNode()
    n.current_rgb = np.zeros((90, 160, 3), dtype=np.uint8)
    n.current_depth = np.full((90, 160), 1500, dtype=np.uint16)
    n.status, n.published = [], []
    n.publish_status = n.status.append
    n.publish_mask = lambda mask, *snapshot: n.published.append(mask)
    yield n
    n.cancel_choice()
    n.destroy_node()
    rclpy.shutdown()


def serve(monkeypatch, masks, scores):
    reply = Mock(status_code=200)
    reply.json.return_value = {'masks': [m.tolist() for m in masks], 'scores': scores, 'labels': ['box'] * len(masks)}
    monkeypatch.setattr(seg.requests, 'post', Mock(return_value=reply))


def prompt(node, text='brown box'):
    node.text_prompt_callback(seg.String(data=text))


def test_one_object_publishes_at_once(node, monkeypatch):
    serve(monkeypatch, [box(10, 40)], [0.9])
    prompt(node)
    assert node.status == ['SEGMENTING', 'SUCCESS'] and len(node.published) == 1


def test_two_objects_ask_and_the_choice_publishes_that_one(node, monkeypatch):
    serve(monkeypatch, [box(10, 40), box(120, 150)], [0.9, 0.8])
    prompt(node)
    assert node.status[-1].startswith('MULTIPLE ') and node.published == []
    listed = json.loads(node.status[-1].split(' ', 1)[1])
    assert [(c['side'], c['distance_m']) for c in listed] == [('left', 1.5), ('right', 1.5)]
    node.choose(1, 'chosen')
    assert node.status[-1] == 'SUCCESS' and node.published[0][45, 130] and not node.published[0][45, 20]
    node.choose(0, 'late')  # nothing open any more: ignored
    assert len(node.published) == 1


def test_out_of_range_choice_takes_the_best(node, monkeypatch):
    serve(monkeypatch, [box(10, 40), box(120, 150)], [0.9, 0.8])
    prompt(node)
    node.choose(7, 'chosen')
    assert node.published[0][45, 20]


def test_new_prompt_drops_the_open_question(node, monkeypatch):
    serve(monkeypatch, [box(10, 40), box(120, 150)], [0.9, 0.8])
    prompt(node)
    serve(monkeypatch, [box(10, 40)], [0.9])
    prompt(node)
    assert node.status[-1] == 'SUCCESS' and node.pending is None and node.choice_timer is None
