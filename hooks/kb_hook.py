"""MkDocs hook: regenerate the dashboard, area pages, links and nav on every build.

This only makes `mkdocs serve` pick up changes live. The real logic is in
scripts/kb.py, which also runs standalone (`make build` runs
`python scripts/kb.py build` before `mkdocs build`), so nothing depends on this hook.
"""
import importlib.util
from pathlib import Path

KB_PATH = Path(__file__).resolve().parent.parent / "scripts" / "kb.py"


def _load_kb():
    # Load fresh every time so edits to scripts/kb.py apply while `mkdocs serve` runs.
    spec = importlib.util.spec_from_file_location("kritikadhi_kb", KB_PATH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def on_config(config, **kwargs):
    result = _load_kb().build(quiet=True)
    config.nav = result["nav"]
    return config
