import { tr } from 'srf-viz/i18n';
import type { NavigationHost } from '../NavigationHost.ts';

/** localization 인데 아직 map→odom 이 없다: 지도 위에 안내 */
export class LocalizingHint implements SrfViz.Overlay {
  readonly order = 99;

  constructor(private readonly host: NavigationHost) {}

  draw2d(context: CanvasRenderingContext2D) {
    if (this.host.latest('slam_status')?.data !== 'localization' || this.host.lookup('map', 'odom')) return;
    context.fillStyle = 'rgba(255, 179, 107, 0.95)';
    context.font = '13px system-ui';
    context.fillText(tr('srf-nav.navigation.localizing_set_it_right_away'), 14, 24);
  }
}
