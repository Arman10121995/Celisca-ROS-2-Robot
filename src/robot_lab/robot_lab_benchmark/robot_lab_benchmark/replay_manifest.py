"""One experiment manifest for the GUI queue and ``robot-lab-concurrent``.

A manifest lists exact jobs (the RunSpec fields) and the source revision it
was written at.  The GUI's Concurrent experiments queue saves and loads it,
and the CLI runs it, so a queue built in either can be replayed in the other.
A finished job's ``run.json`` (or a run folder) loads as a replay of that job:
its recorded command, workload, seed and budgets, nothing re-derived.

Session presets that a command names (the fleet and aerial ``session:=`` files)
are hashed when the manifest is written and checked when it is loaded, so a
replay never runs a preset that changed or disappeared.
"""
from dataclasses import asdict, fields
import hashlib
import json
from pathlib import Path

from .concurrent_runner import RunSpec, source_provenance

SCHEMA = 'robot_lab.experiment_manifest.v1'
_FIELDS = tuple(item.name for item in fields(RunSpec))


def _preset_paths(command):
    paths = []
    for part in command:
        name, separator, value = part.partition(':=')
        if separator and (name.endswith('preset') or name.endswith('session')) and value.endswith(('.yaml', '.yml', '.json')):
            paths.append(value)
    return paths


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def job_record(specification):
    """The manifest entry of one validated RunSpec."""
    specification.validate()
    record = asdict(specification)
    presets = {path: _sha256(path) for path in _preset_paths(specification.command) if Path(path).is_file()}
    if presets:
        record['preset_sha256'] = presets
    return record


def build_manifest(specifications, created_by, provenance=None):
    if created_by not in ('gui', 'cli'):
        raise ValueError('created_by is gui or cli')
    return dict(schema=SCHEMA, created_by=created_by,
                source=source_provenance() if provenance is None else provenance,
                jobs=[job_record(specification) for specification in specifications])


def write_manifest(path, specifications, created_by, provenance=None):
    manifest = build_manifest(specifications, created_by, provenance)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(manifest, indent=2)+'\n')
    return manifest


def _specification(entry, origin):
    unknown = set(entry) - set(_FIELDS) - {'preset_sha256'}
    if unknown:
        raise ValueError('%s: unknown job fields %s' % (origin, ', '.join(sorted(unknown))))
    for path, digest in (entry.get('preset_sha256') or {}).items():
        if not Path(path).is_file():
            raise ValueError('%s: preset %s is missing' % (origin, path))
        if _sha256(path) != digest:
            raise ValueError('%s: preset %s changed since the manifest was written' % (origin, path))
    specification = RunSpec(**{name: entry[name] for name in _FIELDS if name in entry})
    specification.validate()
    return specification


def _from_run(record, origin):
    """A finished job's run.json as the RunSpec that replays it."""
    if not isinstance(record.get('command'), list) or 'requested_budgets' not in record:
        raise ValueError('%s: not a robot-lab-concurrent run.json' % origin)
    budgets = record['requested_budgets']
    entry = dict(command=record['command'], task_command=record.get('task_command') or [],
                 selection=dict(record.get('selection') or {}, replay_of=str(origin)),
                 seed=record.get('seed_requested', 42), workload=record.get('workload') or {},
                 readiness_topic=record.get('readiness_topic') or '/clock',
                 duration_s=budgets['duration_s'], startup_timeout_s=budgets['startup_timeout_s'],
                 max_rss_mb=budgets['max_rss_mb'], max_cpu_percent=budgets['max_cpu_percent'],
                 max_log_mb=budgets['max_artifact_mb'])
    if record.get('readiness_stall_s') is not None:
        entry['readiness_stall_s'] = record['readiness_stall_s']
    return _specification(entry, origin)


def load_specifications(path):
    """RunSpecs from a manifest, a plain RunSpec list, a run.json or a run folder."""
    path = Path(path)
    if path.is_dir():
        runs = [path/'run.json'] if (path/'run.json').is_file() else sorted(path.glob('*/run.json'))
        if not runs:
            raise ValueError('%s holds no run.json' % path)
        return [_from_run(json.loads(run.read_text()), run) for run in runs]
    document = json.loads(path.read_text())
    if isinstance(document, list):
        return [_specification(entry, '%s job %d' % (path, index)) for index, entry in enumerate(document)]
    if document.get('schema') == SCHEMA:
        return [_specification(entry, '%s job %d' % (path, index)) for index, entry in enumerate(document['jobs'])]
    return [_from_run(document, path)]
