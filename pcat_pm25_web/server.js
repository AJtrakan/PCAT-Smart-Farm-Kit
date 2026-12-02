// PCAT PM2.5 dashboard - https://iot.pcat.in.th/PM2.5
// MQTT <prefix>/<dev>/data (JSON) + /status -> PostgreSQL pm25_readings -> หน้าเว็บ
const http = require('http');
const fs = require('fs');
const path = require('path');
const mqtt = require('mqtt');
const { Pool } = require('pg');

const BASE = '/PM2.5';
const PORT = +process.env.PORT || 3102;
const PREFIX = process.env.MQTT_PREFIX || 'PCAT_PM25';
const pool = new Pool();
const SWAP = new Set((process.env.SWAP_PAIRS || '').split(',').map(s => s.trim()).filter(Boolean));
const devices = {};   // dev -> {name, last, status, seen}

async function initDb() {
  await pool.query(`CREATE TABLE IF NOT EXISTS pm25_readings (
    id BIGSERIAL PRIMARY KEY, dev TEXT NOT NULL, ts TIMESTAMPTZ NOT NULL DEFAULT now(),
    pm1 REAL, pm25 REAL, pm10 REAL, payload JSONB)`);
  await pool.query('CREATE INDEX IF NOT EXISTS pm25_dev_ts ON pm25_readings (dev, ts DESC)');
  const r = await pool.query(`SELECT DISTINCT ON (dev) dev, ts, payload FROM pm25_readings ORDER BY dev, ts DESC`);
  for (const row of r.rows) devices[row.dev] = { name: row.payload?.name || '', last: { ...row.payload, ts: row.ts }, status: 'unknown', seen: row.ts };
}

function num(v) { const n = Number(v); return Number.isFinite(n) ? n : null; }

function startMqtt() {
  const c = mqtt.connect(process.env.MQTT_URL, {
    username: process.env.MQTT_USERNAME, password: process.env.MQTT_PASSWORD,
    clientId: 'pcat-pm25-web-' + Math.random().toString(16).slice(2, 8), reconnectPeriod: 5000,
  });
  c.on('connect', () => { console.log('mqtt connected'); c.subscribe([`${PREFIX}/+/data`, `${PREFIX}/+/status`]); });
  c.on('error', e => console.log('mqtt error', e.message));
  c.on('message', async (topic, buf) => {
    const [, dev, kind] = topic.split('/');
    if (!dev || !/^[A-Za-z0-9_-]{1,24}$/.test(dev)) return;
    const d = devices[dev] || (devices[dev] = { name: '', last: null, status: 'unknown', seen: null });
    if (kind === 'status') { d.status = buf.toString().slice(0, 16); return; }
    let j; try { j = JSON.parse(buf.toString()); } catch { return; }
    const p = { pm1: num(j.pm1), pm25: num(j.pm25), pm10: num(j.pm10) };
    if (p.pm25 === null) return;
    const ts = new Date();
    d.name = String(j.name || '').slice(0, 40);
    d.last = { ...j, ...p, ts };
    d.status = 'online'; d.seen = ts;
    try { await pool.query('INSERT INTO pm25_readings (dev, ts, pm1, pm25, pm10, payload) VALUES ($1,$2,$3,$4,$5,$6)', [dev, ts, p.pm1, p.pm25, p.pm10, j]); }
    catch (e) { console.log('db', e.message); }
  });
}

function send(res, code, body, type = 'application/json; charset=utf-8') {
  res.writeHead(code, { 'Content-Type': type, 'Cache-Control': 'no-store' });
  res.end(typeof body === 'string' || Buffer.isBuffer(body) ? body : JSON.stringify(body));
}

const server = http.createServer(async (req, res) => {
  const u = new URL(req.url, 'http://x');
  let p = u.pathname;
  if (p === BASE) { res.writeHead(301, { Location: BASE + '/' }); return res.end(); }
  if (p.startsWith(BASE)) p = p.slice(BASE.length);
  try {
    if (p === '/' || p === '/index.html') return send(res, 200, fs.readFileSync(path.join(__dirname, 'public/index.html')), 'text/html; charset=utf-8');
    if (p === '/api/devices') {
      const now = Date.now();
      return send(res, 200, Object.entries(devices).map(([dev, d]) => {
        let last = d.last, name = d.name;
        // ติดเซนเซอร์สลับกัน: SWAP_PAIRS=PMC8C9F2,... -> สลับบทบาทขาเข้า/ขาออกตอนแสดงผล (รวมข้อมูลย้อนหลัง)
        if (last && SWAP.has(last.pair) && (last.role === 'in' || last.role === 'out')) {
          const role = last.role === 'in' ? 'out' : 'in';
          name = `${last.pairName || last.pair} ${role === 'in' ? 'ขาเข้า' : 'ขาออก'}`;
          last = { ...last, role, name };
        }
        return { dev, name, status: d.seen && now - new Date(d.seen) < 5 * 60000 ? 'online' : 'offline', last };
      }));
    }
    if (p === '/api/history') {
      const dev = u.searchParams.get('dev') || '';
      const hours = Math.min(Math.max(+u.searchParams.get('hours') || 24, 1), 24 * 31);
      const bucket = hours <= 24 ? 300 : hours <= 168 ? 1800 : 3600;   // วินาที
      const r = await pool.query(`SELECT to_timestamp(floor(extract(epoch FROM ts)/$3)*$3) AS t,
          round(avg(pm1)::numeric,1)::float AS pm1, round(avg(pm25)::numeric,1)::float AS pm25, round(avg(pm10)::numeric,1)::float AS pm10
        FROM pm25_readings WHERE dev=$1 AND ts > now() - make_interval(hours => $2) GROUP BY 1 ORDER BY 1`, [dev, hours, bucket]);
      const a = await pool.query(`SELECT round(avg(pm25)::numeric,1)::float AS avg24 FROM pm25_readings WHERE dev=$1 AND ts > now() - interval '24 hours'`, [dev]);
      return send(res, 200, { dev, hours, rows: r.rows, avg24: a.rows[0].avg24 });
    }
    send(res, 404, { error: 'not found' });
  } catch (e) { console.log(e); send(res, 500, { error: 'server error' }); }
});

initDb().then(() => { startMqtt(); server.listen(PORT, () => console.log('PM2.5 web on', PORT)); })
  .catch(e => { console.error(e); process.exit(1); });
