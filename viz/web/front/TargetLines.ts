type TextHost<Topic extends string> = { subscribe(name: Topic, callback: (message: SrfViz.Messages[2], origin: string) => void, options?: SrfViz.TopicOptions): () => void } & SrfViz.Host;

/** 대상이 여럿이면 로봇마다 그 토픽의 글 한 줄. 하나면 줄이 없다: 패널의 위 칸이 기준 ★ 의 것을 보인다 */
export class TargetLines<Topic extends string> {
  private readonly heard = new Map<string, string>();

  /** empty: 빈 글일 때 보일 말 */
  constructor(private readonly host: TextHost<Topic>, topic: Topic, empty: string, private readonly show: (lines: string[]) => void) {
    host.subscribe(topic, ({ data }, origin) => { this.heard.set(origin, String(data || empty)); this.draw(); }, { allOrigins: true });
    host.targetChanges.subscribe(() => this.draw());
  }

  private draw() {
    const { host } = this, targets = host.targets();
    this.show(targets.length < 2 ? [] : targets.map((origin) => `${origin === host.reference() ? '★' : '·'} ${host.appLabel(origin)}  ${this.heard.get(origin) || '-'}`));
  }
}
