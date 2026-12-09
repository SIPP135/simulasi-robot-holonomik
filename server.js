import http from "node:http";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);

const PORT = Number(process.env.PORT || 5173);

const MIME_TYPES = {
  ".html": "text/html; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".js": "application/javascript; charset=utf-8",
  ".mjs": "application/javascript; charset=utf-8",
  ".json": "application/json; charset=utf-8",
  ".glb": "model/gltf-binary",
  ".woff2": "font/woff2",
  ".woff": "font/woff",
  ".ttf": "font/ttf",
  ".svg": "image/svg+xml",
  ".png": "image/png",
};

function resolveSafePath(urlPath) {
  const cleanUrl = decodeURIComponent(urlPath.split("?")[0]);

  if (cleanUrl.startsWith("/src/")) {
    const target = path.resolve(__dirname, "." + cleanUrl);
    if (target.startsWith(path.resolve(__dirname, "src"))) return target;
    return null;
  }

  if (cleanUrl.startsWith("/vendor/three/")) {
    const rel = cleanUrl.slice("/vendor/three/".length);
    const base = path.resolve(__dirname, "node_modules/three");
    const target = path.resolve(base, rel);
    if (target.startsWith(base)) return target;
    return null;
  }

  if (cleanUrl.startsWith("/vendor/katex/")) {
    const rel = cleanUrl.slice("/vendor/katex/".length);
    const base = path.resolve(__dirname, "node_modules/katex/dist");
    const target = path.resolve(base, rel);
    if (target.startsWith(base)) return target;
    return null;
  }

  const publicBase = path.resolve(__dirname, "public");
  const relPublic = cleanUrl === "/" ? "index.html" : cleanUrl.replace(/^\/+/, "");
  const target = path.resolve(publicBase, relPublic);
  if (target.startsWith(publicBase)) return target;
  return null;
}

const server = http.createServer((req, res) => {
  const filePath = resolveSafePath(req.url || "/");
  if (!filePath || !fs.existsSync(filePath) || fs.statSync(filePath).isDirectory()) {
    res.writeHead(404, { "Content-Type": "text/plain; charset=utf-8" });
    res.end("404 Not Found");
    return;
  }

  const ext = path.extname(filePath).toLowerCase();
  const contentType = MIME_TYPES[ext] || "application/octet-stream";
  const stat = fs.statSync(filePath);

  res.writeHead(200, {
    "Content-Type": contentType,
    "Content-Length": stat.size,
    "Cache-Control": ext === ".glb" ? "public, max-age=3600" : "no-cache",
  });

  fs.createReadStream(filePath).pipe(res);
});

server.listen(PORT, "127.0.0.1", () => {
  console.log(`Tri-Base 3D Kinematics Lab aktif di http://localhost:${PORT}`);
});
