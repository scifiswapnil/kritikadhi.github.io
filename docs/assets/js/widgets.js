/* Tiny widget runtime.
 * A page embeds   <div class="kb-widget" data-widget="NAME" data-foo="1"></div>
 * and a script calls  KB.register("NAME", (el, opts) => { ... })
 * Widgets are (re)mounted on every page load, including Material's instant navigation.
 */
window.KB = window.KB || {
  widgets: {},
  register(name, mount) {
    this.widgets[name] = mount;
    this.mountAll();
  },
  mountAll(root = document) {
    root.querySelectorAll(".kb-widget[data-widget]").forEach((el) => {
      const mount = this.widgets[el.dataset.widget];
      if (!mount || el.dataset.mounted) return;
      el.dataset.mounted = "1";
      try { mount(el, { ...el.dataset }); }
      catch (e) { el.textContent = "Widget failed to load: " + e.message; console.error(e); }
    });
  },
  css(name) {
    return getComputedStyle(document.body).getPropertyValue(name).trim();
  },
};
document$.subscribe(() => KB.mountAll());
