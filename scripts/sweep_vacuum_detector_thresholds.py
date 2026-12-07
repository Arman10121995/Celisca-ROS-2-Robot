#!/usr/bin/env python3
"""Per-class score threshold sweep and false-positive breakdown for the vacuum detector (R13.3).

Reads a detection dump from ``evaluate_vacuum_detector.py --dump`` made at a
low score (0.5) and recounts every class at each threshold in ``--scores``
with the evaluator's own matching (IoU >= 0.5, one truth box per prediction).
Each false positive at ``--explain`` is also classed by what it overlaps:

- **localisation:** a truth box of its own class at IoU 0.1-0.5;
- **confusion:** a truth box of another class at IoU >= 0.3;
- **background:** neither.

``--contained`` first applies the detector's part-box suppression
(``suppress_contained``) at that cover fraction, as the deployed loader does
from 2026-12-07.

    python3 scripts/sweep_vacuum_detector_thresholds.py dump.json --out sweep.json
"""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from evaluate_vacuum_detector import CATEGORY, iou, match  # noqa: E402

CLASSES = tuple(CATEGORY.values())


def count(images, scores):
    """{class: {gt, matched, false_positives}} with a per-class score floor."""
    rows = {name: dict(gt=0, matched=0, false_positives=0) for name in CLASSES}
    for image in images:
        for name in CLASSES:
            predictions = [d for d in image['detections'] if d['cls'] == name and d['score'] >= scores[name]]
            truths = [box for cls, box in image['truth'] if cls == name]
            tp, fp = match(predictions, truths)
            rows[name]['gt'] += len(truths)
            rows[name]['matched'] += tp
            rows[name]['false_positives'] += fp
    return rows


def explain(images, name, score):
    """False positives of one class at one score, by what they overlap."""
    kinds = dict(localisation=0, confusion=0, background=0)
    confused_with = {}
    for image in images:
        predictions = sorted((d for d in image['detections'] if d['cls'] == name and d['score'] >= score),
                             key=lambda d: -d['score'])
        own = [box for cls, box in image['truth'] if cls == name]
        used = set()
        for prediction in predictions:
            best, index = 0., None
            for i, box in enumerate(own):
                if i not in used and iou(prediction['bbox'], box) > best:
                    best, index = iou(prediction['bbox'], box), i
            if index is not None and best >= .5:
                used.add(index)
                continue
            if any(iou(prediction['bbox'], box) >= .1 for box in own):
                kinds['localisation'] += 1
                continue
            others = [(iou(prediction['bbox'], box), cls) for cls, box in image['truth'] if cls != name]
            overlap, cls = max(others, default=(0., None))
            if overlap >= .3:
                kinds['confusion'] += 1
                confused_with[cls] = confused_with.get(cls, 0) + 1
            else:
                kinds['background'] += 1
    return dict(kinds, confused_with=confused_with)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('dump')
    parser.add_argument('--scores', default='0.75,0.8,0.85,0.9,0.95')
    parser.add_argument('--explain', type=float, default=.75, help='score at which false positives are classed')
    parser.add_argument('--contained', type=float, default=None, help='part-box cover fraction (e.g. 0.6)')
    parser.add_argument('--out', default='')
    options = parser.parse_args()
    dump = json.loads(Path(options.dump).read_text())
    if options.contained is not None:
        from robot_lab_vacuum_cleaning.learned_detector import suppress_contained
        for images in dump['datasets'].values():
            for image in images:
                kept = suppress_contained([dict(d, **{'class': d['cls']}) for d in image['detections']],
                                          options.contained)
                image['detections'] = [dict(cls=d['class'], bbox=d['bbox'], score=d['score']) for d in kept]
    floor = float(dump['score_threshold'])
    scores = [float(v) for v in options.scores.split(',')]
    if min(scores + [options.explain]) < floor:
        raise SystemExit('the dump holds detections from %.2f only' % floor)
    result = dict(dump=options.dump, model=dump['model'], scores=scores, contained_cover=options.contained,
                  datasets={})
    for data, images in dump['datasets'].items():
        result['datasets'][data] = dict(
            images=len(images),
            sweep={'%.2f' % score: count(images, {name: score for name in CLASSES}) for score in scores},
            false_positives_at={name: explain(images, name, options.explain) for name in CLASSES},
            explain_score=options.explain)
    print(json.dumps(result, indent=1))
    if options.out:
        Path(options.out).write_text(json.dumps(result, indent=1) + '\n')


if __name__ == '__main__':
    main()
