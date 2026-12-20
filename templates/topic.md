---
id: {{id}}
title: {{title_yaml}}
summary: "One sentence: what this is and why a roboticist cares."
difficulty: {{difficulty}}
status: stub
prerequisites: {{prerequisites}}
also_in: {{also_in}}
tags: []
resources: []        # ids from resources.yml, or {title, url, by, kind}
added: {{date}}
---

# {{title}}

<!-- kb:meta --><!-- /kb:meta -->

## The idea

Start with a picture or an everyday analogy. What problem does this solve on a real robot?
Aim for something a curious teenager could follow.

## The equation

$$
x_{k+1} = A\,x_k + B\,u_k
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $x_k$ | state at step $k$ | where the robot is (and how fast) right now |
| $A$ | dynamics matrix | how the state evolves if we do nothing |
| $B\,u_k$ | input effect | how our command nudges the next state |

</div>

Then say what the whole equation means as one sentence.

## See it

Drive a graph with the same equation so the reader can change a term and watch the effect.
<!-- e.g. <div class="kb-widget" data-widget="pid-tuner"></div> -->

## Worked example

Plug in real numbers, step by step.

## Try it yourself

1. A small exercise using the graph above.
2. A slightly harder one.

## Key takeaways

- 

## Learn more

<!-- kb:resources --><!-- /kb:resources -->
