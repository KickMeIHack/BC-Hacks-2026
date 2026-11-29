# Robot Replay

A scripted visual demonstration for The Protomen's BC Hacks 2026 presentation. This static site is separate from the competition controller and official benchmark.

## Run locally

Open `index.html` in a browser. If you prefer a local web server, run `python -m http.server 8000` from this directory and open http://localhost:8000.

No package installation or build step is required.

Use the sprite buttons to select local images. Custom sprites remain selected during a replay restart but reset on a page refresh. PNG images with transparent backgrounds work best.

## Files

- `index.html`: page structure
- `style.css`: layout and styling
- `app.js`: scripted animation playback and local sprite controls
- `mascot.png`: original presentation mascot
- `explosion.png`: transparent replay animation sprite sheet ([original GIF on GIPHY](https://giphy.com/stickers/pKWCBvHevLcMU))
- `fonts/`: Comic Neue fonts and their licence

Hosted demo: https://bchacks-robot-replay.chic-bead-0369.chatgpt.site/
