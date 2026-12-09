"""Resolve the field's archived P1 input identities to their current files."""
import json
from pathlib import Path, PurePosixPath

from openarm_control.paths import CONFIG_ROOT, REPO_ROOT
from openarm_control.sensing.observations import sha256


REVIEW_NAME = 'p1_review_20261028_v4'
FIELD_REVIEW = REPO_ROOT / 'runtime' / 'preparation-inputs' / REVIEW_NAME
FIELD_REVIEW_SHA256 = 'f27e5d6742b0d407d2cd5a795c5106366a6de247b5b87b270d003c905d6bcc9d'


def review_directory(path):
    """Accept an explicit custom review or either historic name of the field review."""
    path = Path(path)
    if path == Path('runs') / REVIEW_NAME and FIELD_REVIEW.is_dir() and not path.is_dir():
        return FIELD_REVIEW
    directory = path.resolve()
    if directory == FIELD_REVIEW or not FIELD_REVIEW.is_dir():
        return directory
    deployment = Path(json.loads((CONFIG_ROOT / 'baseline_manifest.json').read_bytes())['robot_root'])
    old = deployment / 'pi_left_continuous_policy' / 'runs' / REVIEW_NAME
    return FIELD_REVIEW if directory == old.resolve() else directory


def load_review_inputs(directory):
    """Validate bytes at their current locations while retaining the signed input keys."""
    directory = review_directory(directory)
    summary = directory / 'summary.json'
    if directory == FIELD_REVIEW and sha256(summary) != FIELD_REVIEW_SHA256:
        raise ValueError('Installed P1 review summary changed')
    review = json.loads(summary.read_bytes())
    if not review['checks_completed']:
        raise ValueError('P1 model review incomplete')

    bindings = review['inputs_sha256']
    if directory == FIELD_REVIEW:
        locations = json.loads((CONFIG_ROOT / 'p1_review_inputs.json').read_bytes())
        if bindings.keys() != locations.keys():
            raise ValueError('P1 input path map does not cover the reviewed inputs')
        paths = {source: (REPO_ROOT / relative).resolve() for source, relative in locations.items()}
        for path in paths.values():
            path.relative_to(REPO_ROOT)
    else:
        paths = {source: Path(source) for source in bindings}
    for source, expected in bindings.items():
        if sha256(paths[source]) != expected:
            raise ValueError('P1 input/asset drift: ' + source)
    seed = str(PurePosixPath(review['recording']) / 'owner/readonly_events.jsonl')
    # Older custom reviews may record the seed separately from the asset list.
    return review, paths.get(seed, Path(seed))
