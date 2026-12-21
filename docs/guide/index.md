---
title: How this site works
---

# How this site works

Kritikadhi is a set of Markdown topic pages plus a small generator, `scripts/kb.py`, that wires them together.
You write topics. The generator writes everything that links them: the dashboard, the area pages, the
navigation, the "before this / leads to" boxes, redirects for moved pages and `catalog.json` for agents.

## Where things live

```text
taxonomy.yml                     pillars, sections, their order, planned topics, keywords
redirects.yml                    old URL -> new URL (written by `kb move`)
resources.yml                    curated outside resources, shown on lessons and the Resources page
templates/topic.md               skeleton for a new topic
scripts/kb.py                    the generator and workflow commands
docs/index.md                    the dashboard (hand-written intro + generated block)
docs/<pillar>/index.md           generated pillar page with the roadmap
docs/<pillar>/<section>/<topic>/
    index.md                     the lesson (you write this)
    sim.py                       optional simulation backing the lesson
    *.png / *.svg                images used by the lesson
docs/assets/widgets/*.js         interactive widgets shared by any page
docs/catalog.json                generated, machine-readable index of every topic
```

The site has three pillars, **Sensing** (input), **Thinking** (processing) and **Acting** (output), with
**Intelligence** (machine learning and AI) as a layer underneath that learns from and feeds all three, plus
**Foundations** for prerequisites like maths and electronics. Each pillar is split into a few sections.

Each topic has **exactly one home folder**. If it matters to another pillar too, list it in `also_in` and
it also appears on that pillar's page. That is how overlapping subjects avoid being duplicated.

## Topic front matter

```yaml
---
id: pid-control              # stable forever: other pages link to this, not to the folder
title: PID Control
summary: One sentence on what it is and why it matters.
difficulty: beginner         # beginner | intermediate | advanced
status: draft                # stub | draft | complete
prerequisites: [transfer-functions, feedback-and-block-diagrams]   # topic ids, may be not-yet-written
also_in: []                  # other pillars where it should be listed, e.g. [thinking]
tags: [feedback, tuning]
added: 2026-12-20
---
```

The pillar and section come from the folder, so moving a folder never requires editing the page.
Prerequisites are ids, so links survive any move. A prerequisite that is not written yet shows as
*"not written yet"* and becomes a link automatically once someone writes it.

## Daily workflow: "today I want to learn X"

```bash
make suggest T="kalman filter"                                  # where does it belong?
make new T="Kalman filter" AREA=sensing/state-estimation
make serve                                                      # open http://127.0.0.1:8000
```

`make new` creates the folder from the template and immediately links it into the home page, the pillar
page and the navigation. If the title matches a *planned* topic, it fills that slot on the roadmap.

## Reorganising later

| You want to… | Do this |
|---|---|
| Rename a pillar or section title | Edit `title` in `taxonomy.yml` |
| Reorder pillars or sections | Reorder them in `taxonomy.yml` |
| Move a topic to another section | `make move FROM=acting/control/path-tracking TO=thinking/motion-planning/path-tracking` |
| Rename a section folder | Rename the slug in `taxonomy.yml`, then `make move FROM=acting/old TO=acting/new` |
| Add a new section | Add it in `taxonomy.yml` with a few `keywords` |
| Keep a pillar out of the top bar | `tab: false` in `taxonomy.yml` (it then sits under Home) |

`move` uses `git mv`, records the old path in `redirects.yml` (old URLs keep working through a redirect
page) and rebuilds. Ids never change, so no other page needs touching.

## Resources

Add an outside course or doc to `resources.yml` with the topic ids it helps with (`topics: [...]`). It then
appears in the "Learn more" section of those lessons, even lessons not written yet, as soon as they exist.
A lesson can also list a one-off link inline in its front matter under `resources:`.

## Interactive widgets

Widgets are small dependency-free JavaScript files in `docs/assets/widgets/`. A page embeds one with:

```html
<div class="kb-widget" data-widget="pid-tuner" data-kp="8"></div>
```

and the widget file calls `KB.register("pid-tuner", (el, opts) => { ... })`. Add the file to
`extra_javascript` in `mkdocs.yml`.

Most widgets are built on the shared helpers in `docs/assets/js/kb-plot.js`: `KB.ui` (sliders, selects,
buttons and a themed canvas), `KB.axes` (plot axes), `KB.loop` (animation), `KB.M` (small matrix maths),
`KB.rng` (seeded random numbers, so demos repeat) and `KB.Heap` (priority queue for search). Widget styles
live in `docs/assets/css/widgets.css`.

## Credits

Lessons adapted from another project name it in a `<p class="kb-credit">` line that links the exact source.
Many algorithm lessons are adapted from [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)
(MIT); their widgets are independent JavaScript re-implementations.

## Maths

Use `$...$` inline and `$$...$$` for display equations. They are rendered with KaTeX.
