import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

export default defineConfig({
  base: '/robostrike-engineering-console/',
  plugins: [react()]
});
