"""Every literal gui_app.texture() path must exist in selfdrive/assets.

A missing asset loads as a 0x0 image and the resize in application.py divides by zero,
which crashes the UI process (seen with icons_mici/exclamation_point.png after it was
removed upstream while sunnypilot code still referenced it).
"""
import re
from pathlib import Path

OPENPILOT_DIR = Path(__file__).resolve().parents[4]
ASSETS_DIR = OPENPILOT_DIR / "selfdrive" / "assets"
TEXTURE_RE = re.compile(r"""gui_app\.texture\(\s*["']([^"']+)["']""")


def _literal_texture_paths():
  found = {}
  for src_dir in ("selfdrive", "system"):
    for py in (OPENPILOT_DIR / src_dir).rglob("*.py"):
      for m in TEXTURE_RE.finditer(py.read_text(encoding="utf-8", errors="ignore")):
        found.setdefault(m.group(1), py.relative_to(OPENPILOT_DIR))
  return found


def test_scan_finds_textures():
  assert len(_literal_texture_paths()) > 50


def test_all_literal_textures_exist():
  missing = {p: str(src) for p, src in _literal_texture_paths().items() if not (ASSETS_DIR / p).is_file()}
  assert not missing, f"missing texture assets: {missing}"
