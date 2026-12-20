/* Ask form: no server. Opens a pre-filled GitHub issue (topic request or question) in a new tab.
 * Usage: <div class="kb-widget" data-widget="ask-form" data-repo="owner/repo"></div>
 */
KB.register("ask-form", (el, opts) => {
  el.classList.add("kb-ask");
  el.innerHTML = `
    <div class="kb-ask-kind" role="radiogroup">
      <label><input type="radio" name="kb-kind" value="topic" checked> Request a topic</label>
      <label><input type="radio" name="kb-kind" value="question"> Ask a question</label>
    </div>
    <input type="text" class="kb-ask-title" placeholder="e.g. How does a quadrotor stay level?" maxlength="120">
    <textarea class="kb-ask-body" rows="5" placeholder="Add any detail: what you already know, what confuses you, a link to a lesson."></textarea>
    <button class="md-button md-button--primary kb-ask-send" type="button">Send on GitHub</button>`;
  const title = el.querySelector(".kb-ask-title"), body = el.querySelector(".kb-ask-body");
  el.querySelector(".kb-ask-send").addEventListener("click", () => {
    const kind = el.querySelector("input[name=kb-kind]:checked").value;
    if (!title.value.trim()) { title.focus(); return; }
    const tpl = kind === "topic" ? "topic-request.yml" : "question.yml";
    const prefix = kind === "topic" ? "Topic request: " : "Question: ";
    const q = new URLSearchParams({ template: tpl, title: prefix + title.value.trim(), details: body.value.trim() });
    window.open(`https://github.com/${opts.repo}/issues/new?${q}`, "_blank", "noopener");
  });
});
