// pagina_controle.h — a página de controle que o cérebro serve em http://IP_DO_CEREBRO/
// Vídeo da ESP32-CAM em cima, joystick na tela, botão PARAR, limites de velocidade e
// a telemetria (giro pedido e giro medido pelo giroscópio). Não usa nada da internet.
#pragma once

const char PAGINA_CONTROLE[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="pt-BR"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Rover</title>
<style>
:root{--bg:#0f1512;--ink:#e8f2ec;--mut:#94ab9f;--em:#00a86b;--red:#e5484d;--pan:#1b2621;--lin:#2c3d34}
*{box-sizing:border-box}
html,body{margin:0;min-height:100%;background:var(--bg);color:var(--ink);font:15px/1.4 system-ui,sans-serif;-webkit-user-select:none;user-select:none;overscroll-behavior:none}
main{max-width:560px;margin:0 auto;padding:10px 12px 16px;display:flex;flex-direction:column;gap:12px}
header{display:flex;justify-content:space-between;align-items:baseline}
h1{font-size:20px;margin:0}
#st{font-size:13px;color:var(--mut)}#st.ok{color:var(--em)}#st.err{color:var(--red)}
.vid{position:relative;background:#000;aspect-ratio:4/3;border-radius:10px;overflow:hidden}
.vid img{width:100%;height:100%;object-fit:contain;display:block}
#semvid{position:absolute;inset:0;margin:0;display:grid;place-items:center;color:var(--mut);text-align:center;padding:20px}
.pad{display:flex;gap:14px;align-items:center}
#jo{position:relative;width:min(58vw,250px);aspect-ratio:1;border-radius:50%;background:var(--pan);border:2px solid var(--lin);flex:none;touch-action:none}
#jo::before,#jo::after{content:"";position:absolute;background:var(--lin)}
#jo::before{left:50%;top:8%;bottom:8%;width:2px}#jo::after{top:50%;left:8%;right:8%;height:2px}
#kn{position:absolute;width:38%;height:38%;left:31%;top:31%;border-radius:50%;background:var(--em);z-index:1;pointer-events:none}
.lat{flex:1;min-width:0;display:flex;flex-direction:column;gap:12px}
button{font:inherit;font-weight:700;border:0;border-radius:10px;padding:14px;background:#26352d;color:var(--ink);min-height:44px}
#stop{background:var(--red);color:#fff;font-size:20px;padding:22px 10px}
label{display:block;font-size:13px;color:var(--mut)}
input[type=range]{width:100%;accent-color:var(--em);min-height:32px}
.num{font-variant-numeric:tabular-nums}
#tel{font-size:13px;color:var(--mut)}
#tel b{color:var(--ink);font-weight:600}
.dica{color:var(--mut);font-size:12px;margin:0}
</style></head><body><main>
<header><h1 id="tit">Rover</h1><span id="st">conectando…</span></header>
<div class="vid"><img id="img" alt="Vídeo da câmera do robô"><p id="semvid">procurando a câmera…</p></div>
<div class="pad">
 <div id="jo" aria-label="joystick: para cima anda, para os lados gira"><div id="kn"></div></div>
 <div class="lat">
  <button id="stop">PARAR</button>
  <label>velocidade máxima: <span id="lv" class="num"></span> m/s
   <input id="vmax" type="range" min="0.05" max="0.45" step="0.05" value="0.20"></label>
  <label>giro máximo: <span id="lw" class="num"></span> rad/s
   <input id="wmax" type="range" min="0.5" max="4" step="0.5" value="2"></label>
  <div id="tel" class="num">avanço <b>0.00</b> m/s<br>giro pedido <b>0.00</b> rad/s<br>giro medido <b>—</b> rad/s</div>
 </div>
</div>
<p class="dica">Arraste o círculo verde: para cima anda, para os lados gira. Solte para parar.
No computador: setas ou W A S D. O robô também para sozinho se a conexão cair.</p>
</main>
<script>
{
const $ = id => document.getElementById(id);
const vmax = $('vmax'), wmax = $('wmax');
let v = 0, w = 0, ocupado = false, falhas = 0, dedo = null;
const teclas = new Set();

function rotulos(){ $('lv').textContent = (+vmax.value).toFixed(2); $('lw').textContent = (+wmax.value).toFixed(1); }
vmax.oninput = wmax.oninput = rotulos; rotulos();

function enviar(){
  if (ocupado) return;
  ocupado = true;
  const ctl = new AbortController();
  const limite = setTimeout(() => ctl.abort(), 400);
  fetch('/cmd?v=' + v.toFixed(3) + '&w=' + w.toFixed(3), {signal: ctl.signal, cache: 'no-store'})
    .then(r => r.json())
    .then(d => {
      falhas = 0;
      $('st').textContent = 'conectado'; $('st').className = 'ok';
      const b = $('tel').querySelectorAll('b');
      b[0].textContent = d.v.toFixed(2);
      b[1].textContent = d.w.toFixed(2);
      b[2].textContent = d.g === null ? '—' : d.g.toFixed(2);
    })
    .catch(() => { if (++falhas > 2) { $('st').textContent = 'sem conexão'; $('st').className = 'err'; } })
    .finally(() => { clearTimeout(limite); ocupado = false; });
}
setInterval(enviar, 80);          // ~12 comandos por segundo; o robô para se ficar 300 ms sem nenhum

const jo = $('jo'), kn = $('kn');
function mover(e){
  const r = jo.getBoundingClientRect();
  let x = (e.clientX - r.left) / r.width * 2 - 1;
  let y = (e.clientY - r.top) / r.height * 2 - 1;
  const m = Math.hypot(x, y);
  if (m > 1) { x /= m; y /= m; }
  kn.style.left = (31 + x * 31) + '%';
  kn.style.top = (31 + y * 31) + '%';
  v = -y * vmax.value;            // para cima = frente
  w = -x * wmax.value;            // para a esquerda = giro positivo
}
function soltar(){
  dedo = null; v = 0; w = 0;
  kn.style.left = kn.style.top = '31%';
  ocupado = false; enviar();
}
jo.addEventListener('pointerdown', e => { dedo = e.pointerId; jo.setPointerCapture(e.pointerId); mover(e); });
jo.addEventListener('pointermove', e => { if (e.pointerId === dedo) mover(e); });
jo.addEventListener('pointerup', soltar);
jo.addEventListener('pointercancel', soltar);
$('stop').addEventListener('click', soltar);

function porTeclado(){
  if (dedo !== null) return;
  const t = k => teclas.has(k);
  const frente = (t('ArrowUp') || t('w')) - (t('ArrowDown') || t('s'));
  const esquerda = (t('ArrowLeft') || t('a')) - (t('ArrowRight') || t('d'));
  v = frente * vmax.value;
  w = esquerda * wmax.value;
}
const nome = e => e.key.length === 1 ? e.key.toLowerCase() : e.key;
addEventListener('keydown', e => { if (e.key === ' ') { teclas.clear(); soltar(); return; } teclas.add(nome(e)); porTeclado(); });
addEventListener('keyup', e => { teclas.delete(nome(e)); porTeclado(); });
addEventListener('blur', () => { teclas.clear(); soltar(); });
document.addEventListener('visibilitychange', () => { if (document.hidden) soltar(); });

const img = $('img'), semvid = $('semvid');
function info(){
  fetch('/info', {cache: 'no-store'}).then(r => r.json()).then(d => {
    $('tit').textContent = 'Rover ' + d.id;
    if (d.cam) { semvid.style.display = 'none'; img.src = 'http://' + d.cam + '/stream'; }
    else { semvid.textContent = 'procurando a câmera…'; setTimeout(info, 1500); }
  }).catch(() => setTimeout(info, 1500));
}
img.addEventListener('error', () => {
  img.removeAttribute('src');
  semvid.textContent = 'vídeo indisponível — a câmera só atende um aparelho por vez. Toque aqui para tentar de novo.';
  semvid.style.display = 'grid';
});
semvid.addEventListener('click', () => { semvid.textContent = 'procurando a câmera…'; info(); });
info();
}
</script></body></html>)rawliteral";
