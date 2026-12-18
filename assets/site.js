(function () {
  var root = document.documentElement;
  var button = document.getElementById('themeToggle');
  if (!button) return;
  var media = window.matchMedia('(prefers-color-scheme: dark)');
  function current() { return root.dataset.theme || (media.matches ? 'dark' : 'light'); }
  function sync() { button.setAttribute('aria-pressed', String(current() === 'dark')); }
  button.addEventListener('click', function () {
    var next = current() === 'dark' ? 'light' : 'dark';
    root.dataset.theme = next;
    try { localStorage.setItem('theme', next); } catch (e) {}
    sync();
  });
  media.addEventListener && media.addEventListener('change', sync);
  sync();
})();
