<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="brand/kritikadhi-lockup-dark.svg">
    <img alt="Kritikadhi" src="brand/kritikadhi-lockup-light.svg" width="360">
  </picture>
</p>

# Kritikadhi

**A one-stop robotics learning portal for people and AI agents.**

Kritikadhi explains robotics visually and conceptually: each topic starts with intuition, then the maths,
then an interactive widget you can play with, then exercises. Every system is input, processing and output. For a robot that is **Sensing**, **Thinking** and **Acting**,
with **Intelligence** (machine learning and AI) as a layer underneath that learns from and feeds all three.
Every topic sits in one of these pillars:

| Pillar | Covers |
|---|---|
| Sensing (input) | sensors, state estimation, localization and mapping, computer vision |
| Thinking (processing) | motion planning, decision making, task planning, multi-robot systems, movement primitives |
| Acting (output) | kinematics, dynamics of robots and vehicles, control, actuators |
| Intelligence (learning, under the loop) | machine learning, learning to act, robot foundation models, autonomy and safety |
| Foundations | mathematics, electronics and embedded, programming, robot software |

It is also built to become a **store of knowledge for agents**. Every topic is plain Markdown with
structured front matter (difficulty, prerequisites, tags), and the build publishes a machine-readable
[`catalog.json`](docs/catalog.json) of the whole topic graph, so a retrieval (RAG) system or an MCP server
can index it later without scraping HTML.

Topics are learned in any order. Every page says what to know *before* it and what it *leads to*,
and the dashboard shows what has been written and what is still planned.

## Quick start

Needs Python 3.10+ and `make`.

```bash
make setup     # create .venv and install MkDocs Material
make serve     # live preview at http://127.0.0.1:8000
```

Without `make`:

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python scripts/kb.py build && .venv/bin/mkdocs serve
```

## Resources

`resources.yml` curates outside courses, docs and tools (for example NVIDIA's free Physical AI courses).
They appear on the Resources tab and in the "Learn more" section of the lessons they are tagged with.

## Adding a topic ("today I want to learn X")

```bash
make suggest T="kalman filter"                       # ranks the best pillar/section
make new T="Kalman filter" AREA=sensing/state-estimation DIFF=intermediate
```

This creates `docs/sensing/state-estimation/kalman-filter/index.md` from the template and
links it into the home page, its pillar page and the navigation straight away. Write the lesson, keep
`make serve` running, and refresh the browser.

## How it is organised

```text
taxonomy.yml          the topic map: pillars, sections, order, planned topics, keywords
docs/<pillar>/<section>/<topic>/index.md   one folder per topic (+ optional sim.py, images)
docs/assets/widgets/  interactive JavaScript widgets
scripts/kb.py         generator + workflow commands (new, suggest, move, build, check, list)
redirects.yml         old URL -> new URL, kept forever
resources.yml         curated outside resources (courses, docs, tools)
agents/               context for AI agents only (not published on the site)
brand/                logo files (lockups, 512 px icons) for the README and social use
overrides/            theme overrides: header logo icon and favicon links
templates/            skeletons for new topics
```

The design keeps reorganising cheap:

- **One home folder per topic**, plus `also_in: [other-pillar]` to list it in another pillar. Overlaps are
  cross-listed, never duplicated.
- **Stable ids.** Pages link to prerequisites by `id`, not by path, and the pillar comes from the folder.
  Moving a folder needs no edits anywhere.
- **Everything that links pages is generated** from `taxonomy.yml` and front matter: home page, pillar
  pages, navigation, "before this / leads to" boxes, redirects and `catalog.json`.
- **`make move FROM=... TO=...`** moves a topic or a whole subarea with `git mv` and records a redirect,
  so old URLs keep working.

Details and the front matter reference are in [docs/guide/index.md](docs/guide/index.md), which is also
the "Guide" page on the site.

## Commands

| Command | What it does |
|---|---|
| `make serve` | Live preview with auto-regenerated links |
| `make new T="Title" AREA=pillar/section [DIFF=beginner]` | Create a topic |
| `make suggest T="..."` | Where should a topic live? |
| `make move FROM=acting/control/x TO=thinking/motion-planning/x` | Move and keep old URLs working |
| `make check` | Validate front matter (missing fields, duplicate ids, unknown sections) |
| `make build` | Regenerate, validate and build the static site into `site/` |
| `make list` | List all topics |

## Deployment

`.github/workflows/deploy.yml` builds the site on every push to `main` and publishes it to GitHub Pages.
To turn it on, set **Settings → Pages → Source** to **GitHub Actions**. The site is served at
[kritikadhi.com](https://kritikadhi.com) (custom domain set in Pages settings and in `docs/CNAME`).

## Toolchain notes

The site uses [MkDocs](https://www.mkdocs.org/) 1.6 with [Material for MkDocs](https://squidfunk.github.io/mkdocs-material/)
and KaTeX for maths. Material is in maintenance mode (security fixes until May 2027) and its authors'
successor is [Zensical](https://zensical.org/), which reads the same `mkdocs.yml`. The generator does not
depend on any MkDocs plugin: it writes plain Markdown, HTML and JSON, so switching generators later only
means swapping the build command. `requirements.txt` pins MkDocs below 2.0, which drops plugin support.

## Credits

Many lessons and widgets (39 of them, across Sensing, Thinking and Acting) are adapted from
[PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) by Atsushi Sakai and contributors, used under
the MIT License (Copyright (c) 2016 - now Atsushi Sakai and other contributors). The widgets are independent
JavaScript re-implementations of those algorithms. Each derived lesson names and links the exact PythonRobotics
folder it is based on, and the `python-robotics` entry in `resources.yml` lists them all.

## License

- Code (scripts, hooks, widgets, `sim.py` files): [MIT](LICENSE)
- Lesson content (text, diagrams, images under `docs/`): [CC BY 4.0](LICENSE-CONTENT)
