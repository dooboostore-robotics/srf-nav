import type { CostmapValues } from './NavigationPanel.ts';
import type { NavigationHost } from './NavigationHost.ts';

/** global · local costmap 노드의 파라미터 */
export class CostmapSettings {
  constructor(private readonly host: NavigationHost) {}

  async read(): Promise<Partial<CostmapValues>> {
    const { values: global = {} } = await this.host.getParameters('global_costmap', ['inflation_radius', 'cost_scaling_factor']);
    const { values: local = {} } = await this.host.getParameters('local_costmap', ['inflation_radius', 'cost_scaling_factor', 'width', 'height']);
    return { globalInflation: global.inflation_radius, globalScaling: global.cost_scaling_factor, localInflation: local.inflation_radius, localScaling: local.cost_scaling_factor, localWidth: local.width, localHeight: local.height };
  }

  /** 안 받은 값이 있으면 까닭을 던진다 */
  async write(values: CostmapValues) {
    const global = await this.host.setParameters('global_costmap', { inflation_radius: values.globalInflation, cost_scaling_factor: values.globalScaling });
    const local = await this.host.setParameters('local_costmap', { inflation_radius: values.localInflation, cost_scaling_factor: values.localScaling, width: values.localWidth, height: values.localHeight });
    const failed = [...(global.results || []), ...(local.results || [])].find((item) => !item.successful);
    if (failed) throw new Error(failed.reason);
  }
}
