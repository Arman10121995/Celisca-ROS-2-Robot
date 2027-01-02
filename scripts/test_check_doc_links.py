"""The documentation link checker on a small synthetic tree."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from check_doc_links import anchors, broken_links  # noqa: E402


def test_headings_get_githubs_names():
    text = '# A `bench` hand (PyBullet, URDF)\n## Run\n```bash\n# not a heading\n```\n## Run\n'
    assert anchors(text) == {'a-bench-hand-pybullet-urdf', 'run', 'run-1'}


def test_reports_missing_untracked_and_unknown_sections(tmp_path):
    (tmp_path/'docs').mkdir()
    (tmp_path/'docs'/'guide.md').write_text('## Use it\n')
    (tmp_path/'docs'/'local.json').write_text('{}')
    (tmp_path/'README.md').write_text(
        '[a](docs/guide.md#use-it) [b](docs) [c](https://example.org/x) [d](#top)\n# Top\n'
        '[e](docs/gone.md) [f](docs/local.json) [g](docs/guide.md#old) `[h](code.md)`\n')
    count, broken = broken_links(tmp_path, ['README.md', 'docs/guide.md'])
    assert count == 6
    assert [(link, reason) for _, link, reason in broken] == [
        ('docs/gone.md', 'missing'), ('docs/local.json', 'not in git'), ('docs/guide.md#old', 'no such heading')]
