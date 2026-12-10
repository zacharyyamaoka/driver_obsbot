# driver-obsbot

<!-- WHY this README is light (Zach, 2026-12-10): it is the repo's map of content — what it is, how to start, where
everything else lives. Its links go to the published docs pages, so they work on GitHub and on the docs home
alike. The depth lives in docs/ (single source of truth); the docs home includes the marked sections
below verbatim (pymdownx.snippets), so they are written once. Headings are the package standard: keep them. -->

<!-- --8<-- [start:overview] -->
**OBSBOT PTZ webcam driver: V4L2 controls and frames in, the same API on the real camera and its twin**

The OBSBOT Tiny 4K's real driver and its twin behind one API, with a generic conf_get/conf_set over the V4L2 controls that the twin accepts, rejects, clamps and quantises as the UVC device does, and the dora-rs wrapper (service, protocol obsbot-net/1, gateway, CLI, status) around it.

📖 **[Docs](https://zacharyyamaoka.github.io/driver-obsbot/)** · [Gallery](https://zacharyyamaoka.github.io/driver-obsbot/gallery/) · [Contract](https://zacharyyamaoka.github.io/driver-obsbot/explanation/contract/) · [Decisions](https://zacharyyamaoka.github.io/driver-obsbot/peps/)
<!-- --8<-- [end:overview] -->

## Install

<!-- --8<-- [start:install] -->
```bash
pip install "driver-obsbot @ git+https://github.com/zacharyyamaoka/driver-obsbot"
```
<!-- --8<-- [end:install] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
```python
import driver_obsbot

print(driver_obsbot.hello("world"))
```
<!-- --8<-- [end:quickstart] -->

## Scope

<!-- --8<-- [start:scope] -->
**In scope:**

- TODO: the one job, in a line or two.

**Out of scope, and where to look instead:**

- TODO: what callers do themselves, with a link to the package that does it.
<!-- --8<-- [end:scope] -->

## Docs

<!-- --8<-- [start:docs-map] -->
| | |
|---|---|
| [Tutorial](https://zacharyyamaoka.github.io/driver-obsbot/tutorial/) | learn it by doing, simple → complex (the gallery, in order) |
| [How-to](https://zacharyyamaoka.github.io/driver-obsbot/how-to/) | recipes for one goal each |
| [Reference](https://zacharyyamaoka.github.io/driver-obsbot/reference/) | the API, generated from the code |
| [Explanation](https://zacharyyamaoka.github.io/driver-obsbot/explanation/) | why: the [contract](https://zacharyyamaoka.github.io/driver-obsbot/explanation/contract/), the [decisions](https://zacharyyamaoka.github.io/driver-obsbot/peps/) |
<!-- --8<-- [end:docs-map] -->

## Decisions

One record per real decision, in [`docs/peps/`](docs/peps/) (newest first; all of them on the
[docs site](https://zacharyyamaoka.github.io/driver-obsbot/peps/)).

<!-- package-graph:decisions — generated from docs/peps frontmatter by tools/package_graph.py -->
- [0001 · driver-obsbot follows the package standard (package_template)](docs/peps/0001-adopt-the-package-standard.md) — accepted, 2026-12-10
<!-- /package-graph:decisions -->

## Built on

<!-- --8<-- [start:built-on] -->
<!-- package-graph:built-on — generated from package.toml by tools/package_graph.py; edit package.toml -->
_Nothing yet: add `[[built_on]]` entries to package.toml._
<!-- /package-graph:built-on -->
<!-- --8<-- [end:built-on] -->

## Used by

<!-- --8<-- [start:used-by] -->
<!-- package-graph:used-by — generated from the other packages' built_on by tools/package_graph.py; never hand-edit -->
_No package under the scanned roots lists this one in its `built_on` yet._
<!-- /package-graph:used-by -->
<!-- --8<-- [end:used-by] -->

## License

MIT
