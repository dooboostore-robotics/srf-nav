import { t } from 'srf-viz/i18n';
import defineNavPluginChoice, { type NavPluginChoice } from './NavPluginChoice.ts';
import type { NavigationHost, ServerPlugins } from './NavigationHost.ts';

const short = (type: string) => type.slice(type.lastIndexOf(':') + 1);

/**
 * 경로 계획기 · 주행 제어기 고르기: 목록과 지금 것은 노드가 말하고 (<노드>/list_plugins), 고르면 바로 바꾼다 (<노드>/set_plugin, 달리는 중에도).
 * 플러그인은 App 마다 다르니 기준 ★ 에게만
 */
export class ServerPluginChoice {
  readonly element: NavPluginChoice;
  private turn = 0;  // 늦게 온 옛 답은 버린다
  private timer = 0;  // 보이는 동안

  constructor(private readonly host: NavigationHost, private readonly label: SrfViz.Said, private readonly node: string) {
    const { window } = host;
    this.element = Object.assign(window.document.createElement(defineNavPluginChoice(window)) as NavPluginChoice, { label, choose: (plugin: string) => this.choose(plugin) });
    host.references.subscribe(() => {  // 앞 로봇의 목록에서 고른 것이 새 로봇으로 가지 않게
      ++this.turn;
      this.element.show([], '', true, '');
      if (this.timer) this.read();
    });
  }

  start() {
    this.timer = this.host.window.setInterval(() => this.read(), 2000);  // 다른 화면에서 바꾼 것도 보인다
    this.read();
  }
  stop() {
    this.host.window.clearInterval(this.timer);
    this.timer = 0;
  }

  private async read() {
    const mine = ++this.turn;
    let answer: ServerPlugins = {}, problem = '';
    try { answer = await this.host.callService('nav/list_plugins', { node: this.node }); } catch (error) { problem = (error as Error).message; }
    if (mine !== this.turn) return;
    const { loaded = [], available = [], current } = answer, value = current ?? loaded[0]?.id ?? '';
    const options = [
      ...loaded.map((item) => [item.id, short(item.type) === item.id ? item.id : `${short(item.type)} (${item.id})`]),
      ...available.filter((item) => !loaded.some((one) => one.type === item.type)).map((item) => [item.type, short(item.type)]),
    ];
    this.element.show(options, value, current === undefined,  // set_plugin 이 없는 옛 App 은 보기만
      problem ? t('srf-nav.navigation.cannot_read', problem) : t(loaded.find((item) => item.id === value)?.description ?? ''));
  }

  private async choose(plugin: string) {
    ++this.turn;
    this.host.noteReferenceOnly(this.label);
    try {
      const { ok, error } = await this.host.callService('nav/set_plugin', { node: this.node, plugin });
      if (!ok) throw new Error(error);
    } catch (error) {
      this.host.toast(t('srf-nav.navigation.not_switched', (error as Error).message));
    }
    this.read();
  }
}
