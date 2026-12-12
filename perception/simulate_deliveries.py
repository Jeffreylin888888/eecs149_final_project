#!/usr/bin/env python3
"""Reproducible image-level delivery vision demo; never opens a camera or moves hardware.

Run from the repository root:
    python perception/simulate_deliveries.py --output work/delivery-vision

Synthetic color examples train the existing ColorModel. Separately rendered test
images are passed to the unchanged Perception.process, which receives pixels only.
Expected identities/positions are used afterwards to score the detections.
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import cv2
import numpy as np

from perception import Perception, colorful_pixels


WIDTH, HEIGHT = 960, 720
COLORS = {'red': (35, 30, 195), 'green': (50, 150, 40), 'blue': (175, 95, 25)}
DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def marker(marker_id, side=96):
    if hasattr(cv2.aruco, 'generateImageMarker'):
        return cv2.aruco.generateImageMarker(DICTIONARY, marker_id, side)
    return cv2.aruco.drawMarker(DICTIONARY, marker_id, side)


def background():
    yy, xx = np.mgrid[:HEIGHT, :WIDTH]
    level = 235 - 16 * xx / WIDTH - 12 * yy / HEIGHT
    return np.stack([level + 2, level, level - 3], axis=-1)


def render_scene(rng, *, gain=1., noise=2., rotation=0, perspective=False,
                 blur=False, missing_color=None, missing_tag=None,
                 unknown=False, empty=False, shift=0):
    image = background()
    truth = {'figures': {}, 'landmarks': {}, 'bricks': {}}
    if not empty:
        for slot in range(4):
            if slot == missing_tag:
                continue
            tid = 9 if unknown and slot == 3 else slot
            x, y = 120 + 240 * slot, 142
            tag = np.rot90(marker(tid), rotation).copy()
            card = cv2.copyMakeBorder(tag, 24, 24, 24, 24,
                                      cv2.BORDER_CONSTANT, value=255)
            source = np.float32([[0, 0], [143, 0], [143, 143], [0, 143]])
            dest = source + np.float32([x - 72, y - 72])
            if perspective:
                dest += np.float32([[10, 9], [-7, -4], [5, -5], [-9, 8]])
            transform = cv2.getPerspectiveTransform(source, dest)
            warped = cv2.warpPerspective(card, transform, (WIDTH, HEIGHT))
            mask = cv2.warpPerspective(np.full_like(card, 255), transform, (WIDTH, HEIGHT))
            image[mask > 0] = np.repeat(warped[:, :, None], 3, axis=2)[mask > 0]
            corners = np.float32([[[24, 24], [119, 24], [119, 119], [24, 119]]])
            center = cv2.perspectiveTransform(corners, transform)[0].mean(axis=0)
            kind = 'landmarks' if tid == 9 else 'figures'
            truth[kind][tid] = center.tolist()
            # Colored clothes must not become extra cargo. Unknown tags have no person.
            if tid != 9:
                cv2.circle(image, (x, 225), 13, (80, 170, 200), -1)
                cv2.rectangle(image, (x - 18, 242), (x + 18, 278),
                              list(COLORS.values())[slot % 3], -1)
                cv2.rectangle(image, (x - 17, 278), (x + 17, 310), (70, 70, 70), -1)
        for i, (color, bgr) in enumerate(COLORS.items()):
            if color == missing_color:
                continue
            center = (220 + i * 260 + shift, 505 + (i % 2) * 55)
            box = cv2.boxPoints((center, (100, 48), [-18, 25, -35][i])).astype(np.int32)
            cv2.fillConvexPoly(image, box, bgr)
            cv2.line(image, tuple(box[1]), tuple(box[2]), tuple(int(v * 1.12) for v in bgr), 3)
            cv2.line(image, tuple(box[3]), tuple(box[0]), tuple(int(v * .75) for v in bgr), 3)
            truth['bricks'][color] = list(center)
        # Small colored speck, elongated stripe, and neutral block are not bricks.
        cv2.circle(image, (65, 430), 6, COLORS['red'], -1)
        cv2.rectangle(image, (60, 640), (180, 648), COLORS['blue'], -1)
        cv2.rectangle(image, (820, 590), (900, 635), (110, 110, 110), -1)
    image = np.clip(image * gain + rng.normal(0, noise, image.shape), 0, 255).astype(np.uint8)
    if blur:
        image = cv2.GaussianBlur(image, (5, 5), .9)
    return image, truth


def assess(result, truth, want):
    failures, errors = [], []
    for kind, key in [('figures', 'id'), ('landmarks', 'id'), ('bricks', 'color')]:
        actual = Counter(item[key] for item in result[kind])
        expected = Counter(truth[kind].keys())
        if actual != expected:
            failures.append(f'{kind}: expected {dict(expected)}, got {dict(actual)}')
        for item in result[kind]:
            if item[key] in truth[kind]:
                err = float(np.linalg.norm(np.array([item['u'], item['v']]) - truth[kind][item[key]]))
                errors.append(err)
                if err > 6:
                    failures.append(f'{kind} {item[key]}: center error {err:.2f}px > 6px')
            if kind == 'figures' and item.get('name') != f'Person {item[key] + 1}':
                failures.append(f'Incorrect recipient name for ID {item[key]}')
    target = result['target']
    if want in truth['bricks']:
        if target is None or target['color'] != want:
            failures.append(f'Requested {want} target was not selected')
    elif target is not None:
        failures.append(f'Absent {want} target was incorrectly selected')
    return {'passed': not failures, 'failures': failures,
            'max_center_error_px': round(max(errors, default=0), 3)}


def annotate(image, result, title, passed, want):
    """All displayed detections come from detector output, never from scene truth."""
    out = image.copy()
    for item in result['figures'] + result['landmarks']:
        corners = np.array(item['corners'], np.int32)
        cv2.polylines(out, [corners], True, (160, 80, 0), 3)
        label = f"{item.get('name', 'Unassigned')} / ID {item['id']}"
        x = max(5, min(WIDTH - 220, int(item['u']) - 90))
        cv2.putText(out, label, (x, 58), cv2.FONT_HERSHEY_SIMPLEX, .58, (50, 40, 20), 2, cv2.LINE_AA)
    for b in result['bricks']:
        cv2.polylines(out, [np.array(b['box'], np.int32)], True, (15, 15, 15), 3)
        p = (int(b['u']), int(b['v']))
        cv2.drawMarker(out, p, (255, 255, 255), cv2.MARKER_CROSS, 20, 2)
        cv2.putText(out, b['color'].upper(), (p[0] - 35, p[1] - 55),
                    cv2.FONT_HERSHEY_SIMPLEX, .7, (25, 25, 25), 2, cv2.LINE_AA)
    for b in result['ignored']:
        cv2.polylines(out, [np.array(b['box'], np.int32)], True, (130, 130, 130), 1)
    cv2.rectangle(out, (0, 0), (WIDTH, 31), (35, 29, 22), -1)
    cv2.putText(out, f"SYNTHETIC CAMERA | {title}", (15, 22), cv2.FONT_HERSHEY_SIMPLEX,
                .57, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.rectangle(out, (0, 674), (WIDTH, HEIGHT), (35, 29, 22), -1)
    status = 'PASS' if passed else 'FAIL'
    target = want if result['target'] else 'none (not visible)'
    text = f"{status} | {len(result['figures'])} recipients | {len(result['bricks'])} bricks | target: {target}"
    cv2.putText(out, text, (15, 702), cv2.FONT_HERSHEY_SIMPLEX, .62,
                (160, 235, 180) if passed else (120, 120, 255), 1, cv2.LINE_AA)
    return out


def write_image(path, image):
    if not cv2.imwrite(str(path), image):
        raise RuntimeError(f'Could not save {path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('work/delivery-vision'))
    parser.add_argument('--seed', type=int, default=149)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    data = args.output / 'synthetic-model'
    data.mkdir(exist_ok=True)
    # Explicitly match the 150 mm printed delivery tags, not the old 40 mm defaults.
    (data / 'figures.json').write_text(json.dumps({
        'dictionary': 'DICT_4X4_50', 'tag_size_cm': 15.,
        'figures': {str(i): f'Person {i+1}' for i in range(4)}, 'landmarks': {}
    }, indent=2) + '\n')
    # Never read or overwrite real taught colors/calibration.
    model_path = data / 'colors.json'
    model_path.write_text('{"version": 1, "colors": {}}\n')
    per = Perception(str(data), WIDTH, HEIGHT, 55.3)
    training_rng = np.random.default_rng(args.seed)
    for color, bgr in COLORS.items():
        example = np.clip(np.array(bgr) + training_rng.normal(0, 4, (80, 80, 3)), 0, 255).astype(np.uint8)
        write_image(data / f'teach-{color}.png', example)
        per.colors.add(color, colorful_pixels(example), replace=True)
    per.colors.save()
    scenarios = [
        ('normal', 'Four recipients + RGB bricks', {}, 'red'),
        ('dim', 'Dim light: 55% brightness', {'gain': .55}, 'green'),
        ('bright', 'Bright light: 108% brightness', {'gain': 1.08}, 'blue'),
        ('rotated', 'Tags rotated 90 degrees', {'rotation': 1}, 'red'),
        ('perspective', 'Tilted tag cards', {'perspective': True}, 'green'),
        ('blur', 'Mild camera blur', {'blur': True}, 'blue'),
        ('noise', 'Image noise + shifted bricks', {'noise': 5., 'shift': 25}, 'red'),
        ('missing-blue', 'Blue removed: no blue target', {'missing_color': 'blue'}, 'blue'),
        ('missing-person', 'Person 3 tag removed', {'missing_tag': 2}, 'green'),
        ('unknown-tag', 'ID 9 is not a registered person', {'unknown': True}, 'red'),
        ('empty', 'Empty scene: no false detections', {'empty': True}, 'red'),
    ]
    report = {'kind': 'synthetic image-level simulation', 'seed': args.seed,
              'opencv_version': cv2.__version__, 'dictionary': 'DICT_4X4_50',
              'recipient_ids': [0, 1, 2, 3], 'colors': list(COLORS), 'cases': [],
              'limits': 'Synthetic pixels and synthetic color training only. No real camera, robot motion, '
                        'delivery routing, metric distance accuracy or grasping is validated by this demo.'}
    for i, (slug, title, options, want) in enumerate(scenarios):
        # Independent random stream per test; the detector receives no ground truth.
        image, truth = render_scene(np.random.default_rng(args.seed + i + 1), **options)
        result = per.process(image, want=want)
        verdict = assess(result, truth, want)
        image_name = f'{i:02d}-{slug}'
        write_image(args.output / f'{image_name}-input.png', image)
        marked = annotate(image, result, title, verdict['passed'], want)
        write_image(args.output / f'{image_name}-detected.png', marked)
        case = {'name': slug, 'title': title, 'want': want, **verdict,
                'expected': truth, 'detected': result}
        report['cases'].append(case)
        print(f"{'PASS' if verdict['passed'] else 'FAIL'} {slug}: "
              f"{len(result['figures'])} recipients, {len(result['bricks'])} bricks; "
              f"center error {verdict['max_center_error_px']:.2f}px")
        for error in verdict['failures']:
            print('  ' + error)
    report['passed'] = sum(case['passed'] for case in report['cases'])
    report['total'] = len(scenarios)
    (args.output / 'results.json').write_text(json.dumps(report, indent=2) + '\n')
    print(f"\n{report['passed']}/{report['total']} scenarios passed. Evidence: {args.output.resolve()}")
    return 0 if report['passed'] == report['total'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
