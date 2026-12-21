/* Resources page: chips that filter the resource cards by kind (course, book, docs...). */
KB.register("resource-filter", (el) => {
  const cards = [...document.querySelectorAll(".kb-res[data-kind]")];
  if (!cards.length) return;
  const order = ["course", "book", "video", "docs", "code", "tool", "paper", "link"];
  const label = { course: "Courses", book: "Books", video: "Videos", docs: "Docs", code: "Code", tool: "Tools", paper: "Papers", link: "Links" };
  const counts = {};
  cards.forEach((c) => { counts[c.dataset.kind] = (counts[c.dataset.kind] || 0) + 1; });
  const kinds = order.filter((k) => counts[k]).concat(Object.keys(counts).filter((k) => !order.includes(k)));
  el.classList.add("kb-res-filter");
  el.setAttribute("role", "group");
  el.setAttribute("aria-label", "Filter by kind");
  const make = (kind, text, n) => {
    const b = document.createElement("button");
    b.type = "button";
    b.dataset.kind = kind;
    b.innerHTML = `${text}<em>${n}</em>`;
    b.setAttribute("aria-pressed", kind === "all" ? "true" : "false");
    b.addEventListener("click", () => pick(kind));
    el.appendChild(b);
  };
  make("all", "All", cards.length);
  kinds.forEach((k) => make(k, label[k] || k, counts[k]));
  function pick(kind) {
    el.querySelectorAll("button").forEach((b) => b.setAttribute("aria-pressed", String(b.dataset.kind === kind)));
    cards.forEach((c) => { c.hidden = kind !== "all" && c.dataset.kind !== kind; });
    document.querySelectorAll(".kb-res-section, .kb-res-shelf").forEach((s) => {
      s.hidden = !s.querySelector(".kb-res:not([hidden])");
    });
    document.querySelectorAll(".kb-res-map a").forEach((a) => {
      const shelf = document.getElementById(a.hash.slice(1));
      const n = shelf ? shelf.querySelectorAll(".kb-res:not([hidden])").length : 0;
      a.querySelector("em").textContent = n;
      a.classList.toggle("kb-empty", n === 0);
    });
  }
});
