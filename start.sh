#!/bin/bash
set -e
cd "$(dirname "$0")"
if ! command -v node >/dev/null 2>&1; then echo 'Node.js is missing. Install the LTS version from https://nodejs.org/ then rerun.'; exit 1; fi
if [ ! -d node_modules ]; then echo 'Installing dependencies…'; npm install; fi
echo 'Starting Robostrike Engineering Console at http://localhost:5173'
npm run dev
