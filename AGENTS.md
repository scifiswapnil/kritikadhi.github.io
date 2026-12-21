# Working on Kritikadhi

Robotics learning portal built with MkDocs Material. Structure: Sensing (input) -> Thinking (processing) -> Acting (output), with Intelligence (ML and AI, `top: true`) as a layer underneath that trades data with all three, plus Foundations as step 00 at the top. Keep the UI minimal and the topic list short. Read README.md and docs/guide/index.md first.

## When asked to add or learn a topic ("today I want to learn X")

1. `.venv/bin/python scripts/kb.py suggest "X"` to rank where it belongs. If X matches a `planned`
   topic in taxonomy.yml, use exactly that pillar/section so it fills the roadmap slot (the id is the
   slug of the planned title).
2. If nothing fits, add a section (with `keywords` and `planned`) to taxonomy.yml rather than
   forcing it somewhere wrong. Tell the user what you added.
3. `.venv/bin/python scripts/kb.py new "Title" --area pillar/section --difficulty ... --prereq <id> --also-in <area>`
   - prerequisites are topic ids; they may refer to topics not written yet (use the slug of the
     planned title).
   - use `--also-in` for genuine overlaps instead of duplicating a page.
4. Write the lesson in the generated index.md, following the template's sections: The idea, The
   equation, The equation in plain words (`kb-terms` table), See it (a widget), Worked example,
   Try it yourself, Key takeaways, Learn more. Set `status` to draft or complete and write a real
   `summary`.
   - Widgets live in `docs/assets/widgets/<name>.js`, call `KB.register("<name>", ...)`, and must be
     added to `extra_javascript` in mkdocs.yml. Build them with the shared helpers in
     `docs/assets/js/kb-plot.js` (`KB.ui` controls + canvas, `KB.axes`, `KB.loop` animation,
     `KB.M` linear algebra, `KB.rng` seeded random, `KB.Heap`). Widget styles go in
     `docs/assets/css/widgets.css`, theme styles in `extra.css`.
   - Outside sources go in `resources.yml` with the lesson id in `topics`, so they show under
     "Learn more". A lesson adapted from PythonRobotics also gets a `<p class="kb-credit">` line linking
     the exact PythonRobotics folder (MIT), and its id must be in the `python-robotics` entry's `topics`.
5. `.venv/bin/python scripts/kb.py build && .venv/bin/python scripts/kb.py check`, then
   `NO_MKDOCS_2_WARNING=1 .venv/bin/mkdocs build --strict`. Check the page in a browser via
   `make serve` (http://127.0.0.1:8000, or http://robotboy.local:8000 from other devices).

## Lesson style (visual first)

Lessons are visual. The pattern is: a picture or plain-words intuition, then the equation, then the
equation broken down term by term in plain words (the `kb-terms` table), then an interactive graph that
is driven by that same equation so the reader can see it work, then a worked example and exercises.

## The owner's learning

`agents/learning-tracker.md` tracks what the owner is learning (agents only, not on the site). Read it
before suggesting the next topic, and update it when a lesson or resource is finished.

## Rules

- Never hand-edit generated files: pillar/section index.md pages (front matter `generated: true`), the
  `<!-- kb:... -->` blocks, the `kb:nav` block of mkdocs.yml, docs/catalog.json, redirect index.html stubs.
- Never change a topic's `id` once it exists. Move topics with `scripts/kb.py move`, never plain `mv`.
- Do not commit or push unless the user asks.
