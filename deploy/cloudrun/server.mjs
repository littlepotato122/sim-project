import http from 'node:http'
import net from 'node:net'
import fs from 'node:fs'
import path from 'node:path'
import zlib from 'node:zlib'
import { spawn } from 'node:child_process'
import { fileURLToPath } from 'node:url'

const __dirname = path.dirname(fileURLToPath(import.meta.url))
const ROOT = __dirname
const PORT = Number(process.env.PORT || 8080)
const BACKEND_HTTP_PORT = 18080
const BACKEND_WS_PORT = 18081
const WEB_DIST_DIR = path.join(ROOT, 'web', 'dist')
const BIN_PATH = path.join(ROOT, 'bin', 'cuas_server')
const LIB_DIR = path.join(ROOT, 'lib')
const DATA_DIR = path.join(ROOT, 'data')
const DB_PATH = process.env.CUAS_DB_PATH || '/tmp/cuas_sim.db'

const MIME_TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'application/javascript; charset=utf-8',
  '.mjs': 'application/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.czml': 'application/json; charset=utf-8',
  '.png': 'image/png',
  '.jpg': 'image/jpeg',
  '.jpeg': 'image/jpeg',
  '.gif': 'image/gif',
  '.svg': 'image/svg+xml',
  '.ico': 'image/x-icon',
  '.wasm': 'application/wasm',
  '.glb': 'model/gltf-binary',
  '.gltf': 'model/gltf+json',
  '.xml': 'application/xml',
  '.txt': 'text/plain; charset=utf-8',
  '.glsl': 'text/plain; charset=utf-8',
  '.f32': 'application/octet-stream',
  '.u8': 'application/octet-stream',
}

const COMPRESSIBLE_EXTS = new Set(['.html', '.js', '.mjs', '.css', '.json', '.svg', '.xml', '.txt', '.glsl', '.wasm'])

let backendProc = null
let shuttingDown = false

function startBackend() {
  const env = {
    ...process.env,
    LD_LIBRARY_PATH: LIB_DIR + (process.env.LD_LIBRARY_PATH ? `:${process.env.LD_LIBRARY_PATH}` : ''),
  }
  backendProc = spawn(
    BIN_PATH,
    ['--data-dir', DATA_DIR, '--port', String(BACKEND_HTTP_PORT), '--ws-port', String(BACKEND_WS_PORT), '--db', DB_PATH],
    { cwd: ROOT, env, stdio: ['ignore', 'pipe', 'pipe'] }
  )
  backendProc.stdout.on('data', (chunk) => process.stdout.write(`[cuas_server] ${chunk}`))
  backendProc.stderr.on('data', (chunk) => process.stderr.write(`[cuas_server] ${chunk}`))
  backendProc.on('exit', (code, sig) => {
    console.error(`[gateway] cuas_server exited code=${code} sig=${sig}`)
    backendProc = null
    if (!shuttingDown) {
      setTimeout(startBackend, 1000)
    }
  })
}

function waitForBackend(timeoutMs = 15000) {
  const deadline = Date.now() + timeoutMs
  return new Promise((resolve) => {
    const attempt = () => {
      const req = http.get(
        { host: '127.0.0.1', port: BACKEND_HTTP_PORT, path: '/api/v1/health', timeout: 1000 },
        (res) => {
          res.resume()
          if (res.statusCode === 200) return resolve(true)
          if (Date.now() < deadline) setTimeout(attempt, 150)
          else resolve(false)
        }
      )
      req.on('error', () => {
        if (Date.now() < deadline) setTimeout(attempt, 150)
        else resolve(false)
      })
    }
    attempt()
  })
}

function proxyHttp(req, res) {
  const headers = { ...req.headers, host: `127.0.0.1:${BACKEND_HTTP_PORT}` }
  const upstream = http.request(
    {
      host: '127.0.0.1',
      port: BACKEND_HTTP_PORT,
      method: req.method,
      path: req.url,
      headers,
    },
    (upRes) => {
      res.writeHead(upRes.statusCode || 502, upRes.headers)
      upRes.pipe(res)
    }
  )
  upstream.on('error', (err) => {
    if (!res.headersSent) {
      res.writeHead(502, { 'Content-Type': 'application/json; charset=utf-8' })
      res.end(JSON.stringify({ error: `Backend unavailable: ${err.message}` }))
    }
  })
  req.pipe(upstream)
}

function serveStatic(req, res) {
  const rawPath = (req.url || '/').split('?')[0]
  let decoded
  try {
    decoded = decodeURIComponent(rawPath)
  } catch {
    res.writeHead(400)
    res.end('Bad Request')
    return
  }
  let rel = decoded === '/' ? 'index.html' : decoded.replace(/^\/+/, '')
  let filePath = path.resolve(WEB_DIST_DIR, rel)
  if (!filePath.startsWith(WEB_DIST_DIR)) {
    res.writeHead(403)
    res.end('Forbidden')
    return
  }
  if (!fs.existsSync(filePath) || fs.statSync(filePath).isDirectory()) {
    // SPA fallback only for non-asset HTML navigation
    if (path.extname(rel)) {
      res.writeHead(404)
      res.end('Not Found')
      return
    }
    filePath = path.join(WEB_DIST_DIR, 'index.html')
  }

  const ext = path.extname(filePath).toLowerCase()
  const contentType = MIME_TYPES[ext] || 'application/octet-stream'
  const acceptEnc = String(req.headers['accept-encoding'] || '')
  const canGzip = COMPRESSIBLE_EXTS.has(ext) && acceptEnc.includes('gzip')
  const cacheControl = filePath.includes(`${path.sep}assets${path.sep}`)
    ? 'public, max-age=31536000, immutable'
    : 'public, max-age=300'

  const headers = {
    'Content-Type': contentType,
    'Cache-Control': cacheControl,
  }
  if (canGzip) {
    headers['Content-Encoding'] = 'gzip'
    headers['Vary'] = 'Accept-Encoding'
  }

  res.writeHead(200, headers)
  const stream = fs.createReadStream(filePath)
  stream.on('error', () => {
    if (!res.headersSent) res.writeHead(500)
    res.end()
  })
  if (canGzip) {
    stream.pipe(zlib.createGzip({ level: 6 })).pipe(res)
  } else {
    stream.pipe(res)
  }
}

const server = http.createServer((req, res) => {
  const url = req.url || '/'
  if (url.startsWith('/api/') || url.startsWith('/assets/models/') || url.startsWith('/assets/maps/')) {
    proxyHttp(req, res)
    return
  }
  serveStatic(req, res)
})

// Transparent RFC 6455 WebSocket upgrade tunnel -> C++ IXWebSocket (127.0.0.1:18081)
server.on('upgrade', (req, socket, head) => {
  const url = req.url || ''
  if (!url.startsWith('/ws/')) {
    socket.write('HTTP/1.1 404 Not Found\r\n\r\n')
    socket.destroy()
    return
  }
  const upstream = net.connect(BACKEND_WS_PORT, '127.0.0.1', () => {
    let raw = `${req.method} ${url} HTTP/${req.httpVersion}\r\n`
    for (let i = 0; i < req.rawHeaders.length; i += 2) {
      const k = req.rawHeaders[i]
      const v = req.rawHeaders[i + 1]
      if (k.toLowerCase() === 'host') {
        raw += `Host: 127.0.0.1:${BACKEND_WS_PORT}\r\n`
      } else {
        raw += `${k}: ${v}\r\n`
      }
    }
    raw += '\r\n'
    upstream.write(raw)
    if (head && head.length > 0) upstream.write(head)
    upstream.pipe(socket)
    socket.pipe(upstream)
  })
  upstream.on('error', () => {
    try {
      socket.write('HTTP/1.1 502 Bad Gateway\r\n\r\n')
    } catch {}
    socket.destroy()
  })
  socket.on('error', () => upstream.destroy())
  socket.on('close', () => upstream.destroy())
  upstream.on('close', () => socket.destroy())
})

function shutdown() {
  shuttingDown = true
  server.close(() => process.exit(0))
  if (backendProc) {
    backendProc.kill('SIGTERM')
  }
  setTimeout(() => process.exit(0), 3000)
}

process.on('SIGTERM', shutdown)
process.on('SIGINT', shutdown)

startBackend()
waitForBackend().then((ok) => {
  if (!ok) console.warn('[gateway] cuas_server health check timed out, binding HTTP gateway anyway')
  server.listen(PORT, '0.0.0.0', () => {
    console.log(`[gateway] C-UAS Cloud Run gateway listening on 0.0.0.0:${PORT} (HTTP->${BACKEND_HTTP_PORT}, WS->${BACKEND_WS_PORT})`)
  })
})
