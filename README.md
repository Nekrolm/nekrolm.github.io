# nekrolm.github.io

Personal site: blog, tools, CV. Built by GitHub Pages' own Jekyll from this branch — no build step to run.

| What | Where |
|---|---|
| Blog post | `_posts/YYYY-MM-DD-slug.md` with `title:` (and `lang: ru`) in the front matter → `/blog/slug/` |
| Post images | `assets/blog/<slug>/`, referenced as `/assets/blog/<slug>/file.png` |
| Tools catalog | `_data/tools.yml` (+ preview in `assets/tools/`) |
| Profile links | `_data/links.yml` |
| Book | `_data/book.yml` |
| CV | `_data/cv.yml` → `/cv/` (use "Save as PDF" on the page for a PDF) |
| Dice Tray | `dice/` — standalone app, served as is |

Local preview (optional):

```sh
gem install github-pages webrick
LC_ALL=C.UTF-8 github-pages build && ruby -run -e httpd _site -p 4000
```
