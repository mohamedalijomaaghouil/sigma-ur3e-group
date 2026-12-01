"""Annotation quality rule (documented, applied before any evaluation): a rim annotation is ACCEPTED as a reference
only if its click residual rim_fit_rms_px <= 3.0 px AND the bootstrap centre uncertainty <= 3.0 px (both axes);
otherwise rim_qa = rejected (with the reason) and cap_eval excludes it from rim metrics. Clicks are never altered.

  python3 qa_annotations.py rim_labels_B01.yaml
"""
import sys

import yaml

MAX_RMS_PX, MAX_CENTRE_STD_PX = 3.0, 3.0


def main(path):
    d = yaml.safe_load(open(path)) or {}
    n_acc = n_rej = 0
    for ds, frames in d.items():
        for im, r in frames.items():
            if r.get('rim_visibility') == 'unidentifiable' or 'rim_ellipse' not in r:
                r['rim_qa'] = 'not_applicable'
                continue
            std = r.get('rim_param_std') or [None] * 5
            why = []
            if r.get('rim_fit_rms_px', 99) > MAX_RMS_PX:
                why.append(f"click residual {r['rim_fit_rms_px']:.2f} px > {MAX_RMS_PX}")
            if std[0] is None or std[1] is None or max(std[0], std[1]) > MAX_CENTRE_STD_PX:
                why.append(f'centre uncertainty unknown or > {MAX_CENTRE_STD_PX} px')
            r['rim_qa'] = 'rejected' if why else 'accepted'
            r['rim_qa_reason'] = '; '.join(why) if why else f'rms <= {MAX_RMS_PX} px, centre std <= {MAX_CENTRE_STD_PX} px'
            n_rej += bool(why)
            n_acc += not why
    open(path, 'w').write(yaml.safe_dump(d, sort_keys=True))
    print(f'accepted {n_acc}, rejected {n_rej}')
    for ds, frames in sorted(d.items()):
        for im, r in sorted(frames.items()):
            if r.get('rim_qa') == 'rejected':
                print('  rejected', ds, im, '-', r['rim_qa_reason'])


if __name__ == '__main__':
    main(sys.argv[1])
