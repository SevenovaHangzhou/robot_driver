// Soft stop in the header of every page: stops arms and chassis and keeps the drives enabled.
import {softStopView} from './soft-stop-view.mjs';

const POLL_MS = 500;
const REQUEST_TIMEOUT_MS = 4000;
const root = document.getElementById('robot-soft-stop');
const [note, stop, release] = ['note', 'stop', 'release'].map(name => root.querySelector(`[data-part="${name}"]`));
let reply = null;
let failure = '';

function draw() {
  const view = softStopView(reply);
  root.hidden = false;
  note.textContent = failure || view.text;
  note.title = note.textContent;
  note.dataset.tone = failure ? 'bad' : view.tone;
  stop.classList.toggle('latched', view.latched);
  release.hidden = !view.latched;
  release.disabled = !view.canRelease;
}

async function fetchReply(options = {}) {
  const response = await fetch('/api/soft_stop', {...options, signal: AbortSignal.timeout(REQUEST_TIMEOUT_MS)});
  if (response.status === 401) throw new Error('请先登录');
  if (!response.ok) throw new Error(`请求失败（${response.status}）`);
  return response.json();
}

async function send(action) {
  try {
    reply = await fetchReply({method: 'POST', body: JSON.stringify({action})});
    failure = reply.ok ? '' : `${action === 'stop' ? '软急停未执行' : '未解除'}：${reply.message}`;
  } catch (error) {
    failure = `${action === 'stop' ? '软急停结果未知' : '解除结果未知'}：${error.message}`;
  }
  draw();
}

async function poll() {
  try {
    const next = await fetchReply();
    if (next.state !== reply?.state) failure = '';
    reply = next;
  } catch {
    reply = null;
  }
  draw();
  setTimeout(poll, POLL_MS);
}

stop.addEventListener('click', () => send('stop'));
release.addEventListener('click', () => {
  if (window.confirm('解除软急停？驱动仍处于使能状态，解除后新的运动指令会立即生效。')) send('release');
});
poll();
