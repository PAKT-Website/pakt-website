"use strict";

const fs = require("fs");
const http = require("http");
const path = require("path");

const HOST = "127.0.0.1";
const PORT = Number(process.env.PORT || 5173);
const ROOT = path.resolve(__dirname, "..");

const MIME_TYPES = {
  ".css": "text/css; charset=utf-8",
  ".html": "text/html; charset=utf-8",
  ".jpg": "image/jpeg",
  ".js": "text/javascript; charset=utf-8",
  ".mp4": "video/mp4",
  ".pdf": "application/pdf",
  ".png": "image/png",
  ".svg": "image/svg+xml",
  ".txt": "text/plain; charset=utf-8"
};

function resolveRequestPath(requestUrl) {
  let parsed;
  let pathname;

  try {
    parsed = new URL(requestUrl, `http://${HOST}:${PORT}`);
    pathname = decodeURIComponent(parsed.pathname || "/");
  } catch (error) {
    return null;
  }

  const relativePath = pathname === "/" ? "index.html" : pathname.replace(/^\/+/, "");
  const filePath = path.resolve(ROOT, relativePath);

  if (filePath !== ROOT && !filePath.startsWith(ROOT + path.sep)) {
    return null;
  }

  return filePath;
}

function sendNotFound(response) {
  response.writeHead(404, { "Content-Type": "text/plain; charset=utf-8" });
  response.end("Not found\n");
}

function sendMethodNotAllowed(response) {
  response.writeHead(405, {
    "Allow": "GET, HEAD",
    "Content-Type": "text/plain; charset=utf-8"
  });
  response.end("Method not allowed\n");
}

function parseByteRange(rangeHeader, size) {
  if (!rangeHeader) return null;

  const match = /^bytes=(\d*)-(\d*)$/.exec(rangeHeader);
  if (!match) return false;

  const startText = match[1];
  const endText = match[2];
  if (!startText && !endText) return false;

  let start;
  let end;

  if (!startText) {
    const suffixLength = Number(endText);
    if (!Number.isFinite(suffixLength) || suffixLength <= 0) return false;
    start = Math.max(size - suffixLength, 0);
    end = size - 1;
  } else {
    start = Number(startText);
    end = endText ? Number(endText) : size - 1;
  }

  if (!Number.isFinite(start) || !Number.isFinite(end)) return false;
  if (start < 0 || end < start || start >= size) return false;

  return {
    start,
    end: Math.min(end, size - 1)
  };
}

const server = http.createServer((request, response) => {
  if (request.method !== "GET" && request.method !== "HEAD") {
    sendMethodNotAllowed(response);
    return;
  }

  const filePath = resolveRequestPath(request.url);
  if (!filePath) {
    sendNotFound(response);
    return;
  }

  fs.stat(filePath, (statError, stat) => {
    if (statError || !stat.isFile()) {
      sendNotFound(response);
      return;
    }

    const contentType = MIME_TYPES[path.extname(filePath).toLowerCase()] || "application/octet-stream";
    const range = parseByteRange(request.headers.range, stat.size);

    if (range === false) {
      response.writeHead(416, {
        "Accept-Ranges": "bytes",
        "Content-Range": `bytes */${stat.size}`,
        "Content-Type": "text/plain; charset=utf-8"
      });
      response.end("Range not satisfiable\n");
      return;
    }

    if (range) {
      response.writeHead(206, {
        "Accept-Ranges": "bytes",
        "Content-Length": range.end - range.start + 1,
        "Content-Range": `bytes ${range.start}-${range.end}/${stat.size}`,
        "Content-Type": contentType
      });

      if (request.method === "HEAD") {
        response.end();
        return;
      }

      fs.createReadStream(filePath, range).pipe(response);
      return;
    }

    response.writeHead(200, {
      "Accept-Ranges": "bytes",
      "Content-Length": stat.size,
      "Content-Type": contentType
    });

    if (request.method === "HEAD") {
      response.end();
      return;
    }

    fs.createReadStream(filePath).pipe(response);
  });
});

server.listen(PORT, HOST, () => {
  console.log(`Serving PAKT website at http://${HOST}:${PORT}/`);
});
