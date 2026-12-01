import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'
import { resolve } from 'path'

// https://vite.dev/config/
export default defineConfig(({ command }) => ({
  plugins: [react()],
  base: command === 'serve' ? '/' : '/WiggleSolve/',
  resolve: {
    alias: {
      // The core: TypeScript wrapper over the WebAssembly build of the Rust engine
      // (npm run build:wasm). Consumed as source so wrapper edits hot-reload.
      '@wigglesolve/core': resolve(__dirname, '../packages/core/src/web.ts'),
      '@demos':            resolve(__dirname, '../demos'),
      '@definitions':      resolve(__dirname, '../definitions'),
    },
  },
  server: {
    fs: {
      allow: ['..'],
    },
  },
}))
