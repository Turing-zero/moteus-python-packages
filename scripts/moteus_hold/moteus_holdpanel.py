#!/usr/bin/env python3
# Copyright 2025 SN
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0

"""moteus 位置保持守护进程的网页控制面板（仅依赖标准库）

把守护进程的 Unix socket 桥接成一个小网页，浏览器里用键盘点动电机，适合远程操作。

按键（电机按 ID 升序，依次对应 1/2/3 号位）::

    w / s    第 1 个电机 正向 / 反向
    a / d    第 2 个电机 反向 / 正向
    q / e    第 3 个电机 反向 / 正向
    [ / ]    步长减半 / 加倍
    h / x / c    保持 / 释放 / 清故障（作用于全部电机）

Usage::

    moteus_holdpanel.py                              # 只监听 127.0.0.1:8080
    ssh -L 8080:127.0.0.1:8080 <部署机>              # 远程：SSH 隧道后本机打开 http://127.0.0.1:8080
    moteus_holdpanel.py --host 0.0.0.0 --token xxx   # 直接暴露到局域网（必须带 token）
"""

import argparse
import hmac
import json
import os
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from moteus_holdctl import Client, resolve_socket  # noqa: E402

# 网页只允许这些命令，不开放 param / limit / set。
ALLOWED_CMDS = {'status', 'step', 'hold', 'stop', 'clear'}

PAGE = r"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>moteus hold 面板</title>
<style>
:root{--bg:#fff;--fg:#1a1a1a;--mut:#666;--bd:#d0d0d0;--ok:#1a7f37;--bad:#cf222e;--sel:#ddf4ff}
@media(prefers-color-scheme:dark){:root{--bg:#161b22;--fg:#e6edf3;--mut:#8b949e;--bd:#30363d;--ok:#3fb950;--bad:#f85149;--sel:#0c2d4a}}
body{margin:0;padding:16px;background:var(--bg);color:var(--fg);font:14px/1.5 system-ui,sans-serif}
h1{font-size:16px;margin:0 0 4px}
#bus{color:var(--mut);font-size:12px;margin-bottom:12px;font-family:ui-monospace,monospace}
.bar{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin-bottom:12px}
button{font:inherit;color:inherit;background:none;border:1px solid var(--bd);border-radius:6px;padding:4px 12px;cursor:pointer}
button:active{background:var(--sel)}
.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:12px}
.card{border:1px solid var(--bd);border-radius:8px;padding:12px}
.card.flash{background:var(--sel)}
.card h2{font-size:14px;margin:0 0 8px;display:flex;justify-content:space-between}
.st{font-size:12px}.st.hold{color:var(--ok)}.st.off,.st.fault{color:var(--bad)}
.pos{font:600 26px ui-monospace,monospace}
.kv{color:var(--mut);font:12px ui-monospace,monospace;margin:4px 0 10px}
.jog{display:flex;gap:8px}.jog button{flex:1;padding:8px}
kbd{border:1px solid var(--bd);border-radius:4px;padding:0 5px;font:12px ui-monospace,monospace}
#msg{margin-top:12px;min-height:1.5em;color:var(--mut);font-size:12px}
#msg.err{color:var(--bad)}
</style></head><body>
<h1>moteus hold 面板</h1>
<div id="bus">连接中…</div>
<div class="bar">
  <span>步长 <b id="step"></b> rev</span>
  <button onclick="setStep(step/2)">[ 减半</button><button onclick="setStep(step*2)">] 加倍</button>
  <span style="flex:1"></span>
  <button onclick="send('hold','all')">全部保持 <kbd>h</kbd></button>
  <button onclick="send('stop','all')">全部释放 <kbd>x</kbd></button>
  <button onclick="send('clear','all')">清故障 <kbd>c</kbd></button>
</div>
<div class="cards" id="cards"></div>
<div id="msg"></div>
<script>
const KEYS = [['w','s'],['d','a'],['e','q']];  // [正向, 反向]，依次对应第 1/2/3 个电机
const token = new URLSearchParams(location.search).get('token') || '';
let step = +(localStorage.getItem('step') || 0.01), ids = [], busy = false;

function setStep(v){ step = Math.min(0.25, Math.max(0.0005, v)); try{localStorage.setItem('step', step)}catch(e){} document.getElementById('step').textContent = +step.toPrecision(3); }
setStep(step);

async function api(body){
  const r = await fetch('/api/cmd' + (token ? '?token=' + encodeURIComponent(token) : ''),
    {method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify(body)});
  const j = await r.json();
  if(!r.ok) throw new Error(j.error || r.status);
  return j;
}
function say(resp, isErr){
  const m = document.getElementById('msg');
  const errs = (resp.errors || []).map(e => '错误: ' + e);
  m.className = (isErr || errs.length) ? 'err' : '';
  m.textContent = errs.concat(resp.msgs || []).join('  ');
}
async function send(cmd, target, extra){
  try{
    const resp = await api(Object.assign({cmd, ids: target}, extra || {}));
    say(resp); render(resp);
  }catch(e){ say({errors:[e.message]}, true); }
}
const f = (v, n) => (v == null || !isFinite(v)) ? '---' : v.toFixed(n);
function render(resp){
  const d = resp.daemon;
  if(d) document.getElementById('bus').textContent =
    `bus ${d.channel}${d.bus_open ? '' : '(closed)'}  ${d.loop_hz.toFixed(0)}/${d.rate.toFixed(0)} Hz  timeout ${d.timeouts}  reset ${d.resets}`;
  const motors = resp.motors || [];
  ids = motors.map(m => m.id).sort((a,b) => a-b);
  const box = document.getElementById('cards');
  if(box.children.length !== motors.length){
    box.innerHTML = motors.map(m => `<div class="card" id="c${m.id}"></div>`).join('');
  }
  for(const m of motors){
    const k = KEYS[ids.indexOf(m.id)];
    const state = !m.online ? 'off' : m.fault ? 'fault' : m.holding ? 'hold' : 'free';
    document.getElementById('c' + m.id).innerHTML = `
      <h2><span>电机 ${m.id}</span><span class="st ${state}">${state} · ${m.mode_name}</span></h2>
      <div class="pos">${f(m.position, 4)}</div>
      <div class="kv">目标 ${f(m.target, 4)} · 速度 ${f(m.velocity, 3)} · 力矩 ${f(m.torque, 3)}<br>
        Iq ${f(m.q_current, 2)} A · ${f(m.voltage, 1)} V · ${f(m.temperature, 0)} °C · FLT ${m.fault}</div>
      <div class="jog">
        <button onclick="jog(${m.id}, -1)">− ${k ? '<kbd>' + k[1] + '</kbd>' : ''}</button>
        <button onclick="jog(${m.id}, 1)">+ ${k ? '<kbd>' + k[0] + '</kbd>' : ''}</button>
      </div>`;
  }
}
function jog(id, sign){
  const el = document.getElementById('c' + id);
  if(el){ el.classList.add('flash'); setTimeout(() => el.classList.remove('flash'), 120); }
  send('step', [id], {delta: sign * step});
}
document.addEventListener('keydown', e => {
  if(e.ctrlKey || e.metaKey || e.altKey || /^(INPUT|TEXTAREA|SELECT)$/.test(e.target.tagName)) return;
  const key = e.key.toLowerCase();
  for(let i = 0; i < KEYS.length && i < ids.length; i++){
    if(key === KEYS[i][0]) return e.preventDefault(), jog(ids[i], 1);
    if(key === KEYS[i][1]) return e.preventDefault(), jog(ids[i], -1);
  }
  if(e.repeat) return;
  if(key === '[') setStep(step / 2);
  else if(key === ']') setStep(step * 2);
  else if(key === 'h') send('hold', 'all');
  else if(key === 'x') send('stop', 'all');
  else if(key === 'c') send('clear', 'all');
});
async function poll(){
  try{ if(!busy){ busy = true; render(await api({cmd:'status'})); } }
  catch(e){ document.getElementById('bus').textContent = '断开: ' + e.message; }
  finally{ busy = false; }
}
setInterval(poll, 200); poll();
</script></body></html>
"""


def make_handler(sock_path: str, token: str):
    class Handler(BaseHTTPRequestHandler):
        server_version = 'moteus-holdpanel'

        def log_message(self, fmt, *a):  # 状态轮询太频繁，不刷屏
            pass

        def _send(self, code: int, body: bytes, ctype: str) -> None:
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _json(self, code: int, obj) -> None:
            self._send(code, json.dumps(obj).encode(), 'application/json')

        def _authorized(self) -> bool:
            if not token:
                return True
            got = parse_qs(urlparse(self.path).query).get('token', [''])[0]
            return hmac.compare_digest(got, token)

        def do_GET(self):
            if urlparse(self.path).path != '/':
                return self._json(404, {'error': 'not found'})
            if not self._authorized():
                return self._json(403, {'error': 'token 错误，请在 URL 末尾加 ?token=...'})
            self._send(200, PAGE.encode(), 'text/html; charset=utf-8')

        def do_POST(self):
            if urlparse(self.path).path != '/api/cmd':
                return self._json(404, {'error': 'not found'})
            if not self._authorized():
                return self._json(403, {'error': 'token 错误'})
            # 拒绝跨站表单/脚本直接 POST：浏览器同源 fetch 带 JSON 类型，跨站简单请求做不到。
            if self.headers.get('Content-Type', '').split(';')[0] != 'application/json':
                return self._json(415, {'error': '需要 application/json'})
            try:
                length = int(self.headers.get('Content-Length', 0))
                req = json.loads(self.rfile.read(min(length, 4096)))
                if req.get('cmd') not in ALLOWED_CMDS:
                    return self._json(400, {'error': f"不允许的命令 {req.get('cmd')!r}"})
            except (ValueError, AttributeError):
                return self._json(400, {'error': '请求格式错误'})
            try:
                client = Client(sock_path)
            except SystemExit as e:  # Client 连接失败时 SystemExit
                return self._json(502, {'error': str(e)})
            try:
                self._json(200, client.request(**req))
            except (SystemExit, OSError, ValueError) as e:
                self._json(502, {'error': f'守护进程无响应: {e}'})
            finally:
                client.close()

    return Handler


def main() -> None:
    p = argparse.ArgumentParser(description='moteus 位置保持守护进程的网页控制面板')
    p.add_argument('--socket', default=None, help='守护进程 socket（默认同 moteus_holdctl）')
    p.add_argument('--host', default='127.0.0.1',
                   help='监听地址（默认仅本机；远程请用 SSH 隧道，或配合 --token 监听 0.0.0.0）')
    p.add_argument('--port', type=int, default=8080)
    p.add_argument('--token', default=os.environ.get('MOTEUS_HOLD_TOKEN', ''),
                   help='访问口令，网页 URL 加 ?token=...（也可用 $MOTEUS_HOLD_TOKEN）')
    args = p.parse_args()

    if args.host not in ('127.0.0.1', 'localhost', '::1') and not args.token:
        raise SystemExit('监听非本机地址必须指定 --token，否则局域网内任何人都能驱动电机')

    sock_path = resolve_socket(args.socket)
    srv = ThreadingHTTPServer((args.host, args.port), make_handler(sock_path, args.token))
    suffix = f'/?token={args.token}' if args.token else '/'
    print(f'面板 http://{args.host}:{args.port}{suffix}  （守护进程 {sock_path}）')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
