/* Tiny widget runtime.
 * A page embeds   <div class="kb-widget" data-widget="NAME" data-foo="1"></div>
 * and a script calls  KB.register("NAME", (el, opts) => { ... })
 * Widgets are (re)mounted on every page load, including Material's instant navigation.
 *
 * Widget files do not have to be listed in mkdocs.yml: if a page uses a widget that is not registered yet,
 * docs/assets/widgets/NAME.js is loaded on demand. (Files that are listed in extra_javascript still work.)
 */
window.KB = window.KB || {
  widgets: {},
  _loading: {},
  _base: (document.currentScript && document.currentScript.src || "").replace(/js\/widgets\.js(\?.*)?$/, "widgets/"),
  register(name, mount) {
    this.widgets[name] = mount;
    this.mountAll();
  },
  mountAll(root = document) {
    const missing = new Set();
    root.querySelectorAll(".kb-widget[data-widget]").forEach((el) => {
      const mount = this.widgets[el.dataset.widget];
      if (!mount) { missing.add(el.dataset.widget); return; }
      if (el.dataset.mounted) return;
      el.dataset.mounted = "1";
      try { mount(el, { ...el.dataset }); }
      catch (e) { el.textContent = "Widget failed to load: " + e.message; console.error(e); }
    });
    // Scripts listed in extra_javascript run before DOMContentLoaded, so only fetch what is still missing after that.
    if (missing.size && document.readyState !== "loading" && this._base) {
      missing.forEach((name) => {
        if (this._loading[name] || !/^[a-z0-9-]+$/.test(name)) return;
        this._loading[name] = true;
        const s = document.createElement("script");
        s.src = this._base + name + ".js";
        s.onerror = () => console.error("kb: no widget file for", name);
        document.head.appendChild(s);
      });
    }
  },
  css(name) {
    return getComputedStyle(document.body).getPropertyValue(name).trim();
  },
};
document.addEventListener("DOMContentLoaded", () => KB.mountAll());
document$.subscribe(() => KB.mountAll());
