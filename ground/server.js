// Ground station, no dependencies: UDP from board -> browser (SSE), button -> UDP to board.
const dgram = require('node:dgram');
const http = require('node:http');
const fs = require('node:fs');
const path = require('node:path');

const PORT_TELEMETRY = 5005, PORT_COMMAND = 5006, PORT_HTTP = 3000;
const udp = dgram.createSocket('udp4');
const clients = new Set();
let board = null, lastSeq = null, lost = 0;

udp.on('message', (buf, from) => {
  let t;
  try { t = JSON.parse(buf.toString()); } catch { return; }
  if (!t || !Number.isInteger(t.seq)) return;
  if (lastSeq !== null && t.seq < lastSeq) lost = 0;            // board rebooted
  else if (lastSeq !== null) lost += Math.max(0, t.seq - lastSeq - 1);
  lastSeq = t.seq;
  board = from.address;
  const line = `data: ${JSON.stringify({ ...t, lost, board })}\n\n`;
  for (const res of clients) res.write(line);
});
udp.bind(PORT_TELEMETRY);

const send = (cmd) => {
   if (!board) return console.log('board address unknown yet');
  if (cmd !== "HB")  {
    console.log(cmd)
  }
   udp.send(cmd, PORT_COMMAND, board, (err) => {
    if (err) console.error(cmd, '->', board, err.message);    
  });
}
setInterval(() => send('HB'), 500);

http.createServer((req, res) => {
  if (req.method === 'GET' && req.url === '/') {
    res.setHeader('Content-Type', 'text/html; charset=utf-8');
    return res.end(fs.readFileSync(path.join(__dirname, 'index.html')));
  }
  if (req.method === 'GET' && req.url === '/events') {
    res.writeHead(200, { 'Content-Type': 'text/event-stream', 'Cache-Control': 'no-cache' });
    res.flushHeaders();
    clients.add(res);
    return req.on('close', () => clients.delete(res));
  }
  const led = req.method === 'POST' && req.url.match(/^\/led\/([01])$/);
  if (led) { send(`LED ${led[1]}`); res.statusCode = 204; return res.end(); }
  res.statusCode = 404; res.end();
}).listen(PORT_HTTP, '127.0.0.1', () => console.log(`http://localhost:${PORT_HTTP}`));
