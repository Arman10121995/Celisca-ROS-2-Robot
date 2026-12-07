"""Optional torchvision contracts; no weights, downloads or training jobs required."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

torch = pytest.importorskip('torch')
pytest.importorskip('torchvision')

from robot_lab_vacuum_cleaning.learned_detector import LearnedDetector, project_detections, suppress_contained


def test_no_checkpoint_never_loads_network_or_downloads():
    with pytest.raises(FileNotFoundError):
        LearnedDetector('/does/not/exist.pt')


def test_per_class_thresholds_are_checked_before_loading():
    with pytest.raises(ValueError):
        LearnedDetector('/does/not/exist.pt', class_thresh={'dog': 0.5})
    with pytest.raises(ValueError):
        LearnedDetector('/does/not/exist.pt', class_thresh={'sock': 1.5})


def test_per_class_threshold_overrides_the_global_score():
    detector = LearnedDetector.__new__(LearnedDetector)
    detector.ok, detector.score_thresh, detector.class_thresh = True, 0.75, {'sock': 0.9}
    detector.contained_cover, detector.device = 0.6, torch.device('cpu')
    detector.cat_to_class = {1: 'cable', 2: 'pet_waste', 3: 'shoe', 4: 'sock'}
    detector.label_to_class = {'cable': 20, 'sock': 21, 'shoe': 22, 'pet_waste': 23}
    boxes = torch.tensor([[0., 0., 10., 10.], [20., 20., 30., 30.], [40., 40., 50., 50.]])
    detector.model = lambda images: [dict(boxes=boxes, scores=torch.tensor([.8, .8, .95]),
                                          labels=torch.tensor([1, 4, 4]))]
    found = detector.detect(np.zeros((60, 60, 3), np.uint8))
    assert sorted((d['class'], round(d['score'], 2)) for d in found) == [('cable', .8), ('sock', .95)]


def test_part_box_inside_a_stronger_box_of_its_class_is_dropped():
    sock = dict(cls='sock', bbox=[0., 0., 40., 20.], score=.95)
    part = dict(cls='sock', bbox=[25., 2., 40., 18.], score=.8)         # 100 % inside, IoU 0.3
    shoe = dict(cls='shoe', bbox=[25., 2., 40., 18.], score=.8)         # other class: kept
    apart = dict(cls='sock', bbox=[35., 0., 75., 20.], score=.9)        # 1/8 inside: kept
    rows = [dict(d, **{'class': d.pop('cls')}) for d in (part, sock, shoe, apart)]
    kept = suppress_contained(rows)
    assert sorted((d['class'], d['score']) for d in kept) == [('shoe', .8), ('sock', .9), ('sock', .95)]
    assert len(suppress_contained(rows, cover=1.01)) == 4
    cable = [dict(r, **{'class': 'cable'}) for r in rows if r['class'] == 'sock']
    assert len(suppress_contained(cable)) == 3                          # long objects keep part boxes


def test_training_has_disjoint_splits_and_same_input_range_as_inference():
    from PIL import Image
    path = Path(__file__).resolve().parents[3] / 'scripts/train_vacuum_detector.py'
    spec = importlib.util.spec_from_file_location('vacuum_training_contract', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    data = NS(ids=[1, 2, 3, 4], val_ids={2, 4})
    train, val = module.split_dataset(data)
    assert train.indices == [0, 2] and val.indices == [1, 3]
    pixel = module.DetData._default_transform(Image.new('RGB', (2, 2), (255, 128, 0)))
    assert pixel.shape == (3, 2, 2)
    assert pixel[:, 0, 0].tolist() == pytest.approx([1., 128 / 255, 0.])
    with pytest.raises(ValueError):
        module.split_dataset(NS(ids=[1], val_ids={1}))
    with pytest.raises(ValueError, match='same scene'):
        module.split_dataset(NS(ids=[1, 2], val_ids={2}, images=[
            {'id': 1, 'scene': 'same-house'}, {'id': 2, 'scene': 'same-house'}]))
    with pytest.raises(ValueError, match='lacks classes'):
        module.split_dataset(NS(ids=[1, 2], val_ids={2},
                                img2anns={1: [{'category_id': 1}], 2: [{'category_id': 1}]}))


def test_projection_retains_box_and_rejects_non_floor_and_invalid_depth():
    detection = {'class': 'cable', 'label': 20, 'bbox': [1, 1, 4, 4], 'score': .9}
    depth = np.ones((5, 5))
    k = [100., 0., 2., 0., 100., 2., 0., 0., 1.]
    # Optical z is forward in the floor plane; optical y points down.
    transform = np.array([[0., 0., 1., 0.], [-1., 0., 0., 0.],
                          [0., -1., 0., 0.], [0., 0., 0., 1.]])
    obj, = project_detections([detection], depth, k, transform)
    assert obj['bbox'] == [1, 1, 4, 4] and obj['radius'] == .4
    assert obj['x'] == 1.
    assert project_detections([detection], depth * np.nan, k, transform) == []
    assert project_detections([detection], depth, k, np.eye(4)) == []
