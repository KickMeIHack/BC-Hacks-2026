# Robostrike Engineering Console

A local-first web application for engineering dataset inspection, validation, system-status monitoring, diagnostics, test-session tracking, and transparent reporting.

## Scope

This console is infrastructure and monitoring software. It does **not** implement targeting, weapon aiming, firing, tactical movement, or combat optimization.

## macOS quick start

1. Install Node.js LTS from https://nodejs.org/ (if not installed).
2. Open Terminal and `cd` to this project folder.
3. Run:

```bash
chmod +x start.sh
./start.sh
```

4. Open http://localhost:5173 in your browser.
5. Stop with `Ctrl+C` in Terminal.

The first launch installs dependencies automatically. For later launches, dependencies are reused.

## Manual commands

```bash
npm install
npm run dev
```

Production build:

```bash
npm run build
npm run preview
```

## Features

- CSV and Excel import (local browser processing)
- CSV preview/search/export
- Basic schema/data validation and issue table
- Status-field discovery
- Safety-related raw signal display (monitoring only)
- Local activity logs
- Import session tracking (in-memory; resets on refresh)
- JSON session report export
- Transparent metric/provenance labels

## Limitations

- Session history and imported records are held in memory and reset on refresh.
- Validation is generic and should be reviewed against the official schema before treating it as schema-complete.
- The app does not independently authenticate imported benchmark scores.
- No PDF report generation in this initial release.
