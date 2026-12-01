import { StrictMode } from 'react'
import { createRoot } from 'react-dom/client'
import { init } from '@wigglesolve/core'
import './index.css'
import App from './App.tsx'

// The engine is WebAssembly: instantiate it once before the first render.
init().then(() => {
  createRoot(document.getElementById('root')!).render(
    <StrictMode>
      <App />
    </StrictMode>,
  )
})
