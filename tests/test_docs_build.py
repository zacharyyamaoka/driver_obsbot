"""The docs build --strict, and every gallery card shows the example's real result, never mkdocs-gallery's placeholder.

WHY (Zach, /rate bad 2026-12-10: "please ensure that all the gallery thumbnails show something sensible"): the
examples only printed, so their cards were placeholder blobs, and the hardware-only scripts (D0, the two measure_*
studies) showed placeholders too. package_template's gallery_cards hook (6973038) makes a figureless example a strict
warning; this test runs that build so a print-only example can't come back.

Slow (runs every gallery example and the whole site). It deletes docs/gallery first (generated, gitignored), so a
stale figure from an earlier build can't pass for a current one, and writes the site to a temporary directory.
"""

from __future__ import annotations

import hashlib
import os
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
GALLERY = REPO / "docs" / "gallery"
#: Need the real camera, so the docs never run them (mkdocs.yml ignore_pattern keeps them out of the gallery).
HARDWARE_ONLY = ("00_vendor_only", "measure_control_under_load", "measure_optical_motion")


@pytest.fixture(scope="module")
def build(tmp_path_factory) -> subprocess.CompletedProcess:
    site = tmp_path_factory.mktemp("site")
    shutil.rmtree(GALLERY, ignore_errors=True)
    env = {key: value for key, value in os.environ.items() if key != "VIRTUAL_ENV"}
    env.update(NO_MKDOCS_2_WARNING="1", MPLBACKEND="agg")
    result = subprocess.run(["uv", "run", "--project", str(REPO), "--group", "docs", "mkdocs", "build", "--strict",
                             "--site-dir", str(site)], cwd=REPO, capture_output=True, text=True, env=env, timeout=900)
    result.site = site
    return result


def test_docs_build_strict(build):
    assert build.returncode == 0, build.stdout[-3000:] + build.stderr[-3000:]


def test_every_gallery_example_draws_its_result(build):
    assert build.returncode == 0, build.stderr[-3000:]
    examples = sorted(path.stem for path in (REPO / "examples").glob("*.py") if path.stem not in HARDWARE_ONLY)
    assert examples, "the gallery has examples"
    thumbs = {}
    for name in examples:
        figure = GALLERY / "images" / f"mkd_glr_{name}_001.png"
        assert figure.exists(), f"{name} draws no figure, so its card is mkdocs-gallery's placeholder"
        thumb = GALLERY / "images" / "thumb" / f"mkd_glr_{name}_thumb.png"
        assert thumb.exists(), f"{name} has no card"
        thumbs[name] = hashlib.sha256(thumb.read_bytes()).hexdigest()
    # Every placeholder card is the same picture; real results never are.
    assert len(set(thumbs.values())) == len(thumbs), f"two cards are the same picture: {thumbs}"


def test_hardware_only_scripts_stay_out_of_the_gallery(build):
    index = (build.site / "gallery" / "index.html").read_text(encoding="utf-8")
    for name in HARDWARE_ONLY:  # no card (thumbnail) and no page link; the gallery's text may still name the file
        assert f"mkd_glr_{name}_thumb" not in index and f'href="{name}/"' not in index, \
            f"{name} needs the camera, so its card could only be a placeholder"
