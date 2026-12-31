import { InitialPose } from 'srf-map';
import { t } from 'srf-viz/i18n';
import { numberDialog } from 'srf-viz/util';
import { TargetLines } from '../TargetLines.ts';
import { CostmapSettings } from './CostmapSettings.ts';
import { CostmapImages } from './draw/CostmapImages.ts';
import { CostmapOverlay } from './draw/CostmapOverlay.ts';
import { GoalDrawing } from './draw/GoalDrawing.ts';
import { LocalizingHint } from './draw/LocalizingHint.ts';
import { PathDrawing } from './draw/PathDrawing.ts';
import { GoalKeys } from './GoalKeys.ts';
import { Goals } from './Goals.ts';
import { MapGoalTool } from './MapGoalTool.ts';
import type { NavigationHost } from './NavigationHost.ts';
import defineNavigationPanel, { type CostmapValues, type NavigationPanel } from './NavigationPanel.ts';
import { SceneGoalTool } from './SceneGoalTool.ts';
import { ServerPluginChoice } from './ServerPluginChoice.ts';

const PLAN_COLOR = '#ff3d00';  // 진한 주황빨강 — odom 분홍 · costmap 자홍 · 지도 파랑과 겹치지 않게
const LOCAL_PLAN_COLOR = '#54d18c';

/** 이동: 목표 · 경유점을 고르고 보내는 패널과 지도 도구, costmap · 경로 · 목표 표시. 지금 자리 찍기는 srf-map 의 InitialPose */
export class NavigationPlugin implements SrfViz.PluginDefinition {
  private readonly panel: NavigationPanel;
  private readonly goals: Goals;
  private readonly settings: CostmapSettings;
  private slamMode = 'idle';
  private heard = 0;  // goal_status, how many
  readonly menu: SrfViz.PluginMenu<NavigationPanel>;
  readonly overlays: SrfViz.Overlay[];
  /** costmapCanvas: 다른 플러그인의 지도에도 같은 색으로 */
  readonly api: { costmapCanvas: CostmapImages['of'] };

  constructor(private readonly host: NavigationHost) {
    const { window } = host, images = new CostmapImages(window.document);
    this.panel = window.document.createElement(defineNavigationPanel(window)) as NavigationPanel;
    this.goals = new Goals(host, () => this.show(), { left: (distance) => this.panel.showLeft(distance), failed: (why) => this.panel.showStatus(`navigation: ${why}`, 'bad'), lost: () => this.panel.showStatus(t('srf-nav.navigation.connection_lost'), 'warn') });
    this.settings = new CostmapSettings(host);
    this.api = { costmapCanvas: images.of };
    const drawing = new GoalDrawing(host, this.goals), mapTool = new MapGoalTool(this.goals);
    host.addMapTool(mapTool);
    host.add3dTool(new SceneGoalTool(host, this.goals, mapTool, drawing));
    new GoalKeys(window, this.goals);
    this.overlays = this.drawings(images, drawing);
    this.menu = this.makeMenu();
    this.fillPanel();
    this.listen();
    this.show();
    this.readCostmap();
  }

  private drawings(images: CostmapImages, goals: GoalDrawing): SrfViz.Overlay[] {
    const { host } = this;
    // 밝은 지도 위에서도 보이게 굵게 (파랑은 지도 · 셀 선과 묻혔다)
    const plan = new PathDrawing(host, { topic: 'plan', color: PLAN_COLOR, width: 3, marks: true }), local = new PathDrawing(host, { topic: 'local_plan', color: LOCAL_PLAN_COLOR, width: 1.5 });
    return [
      new CostmapOverlay(host, images, { key: 'global_costmap', order: 20, alpha2d: 0.55, alpha3d: 0.6 }),
      new CostmapOverlay(host, images, { key: 'local_costmap', order: 21, alpha2d: 0.6, alpha3d: 0.7 }),
      { key: 'path', topics: ['plan'], label: t('srf-nav.navigation.plan'), color: PLAN_COLOR, order: 30, draw2d: (context, info) => plan.draw2d(context, info), draw3d: (context, info) => plan.draw3d(context, info) },
      { key: 'local_plan', topics: ['local_plan'], label: t('srf-nav.navigation.local_plan'), color: LOCAL_PLAN_COLOR, order: 31, draw2d: (context, info) => local.draw2d(context, info), draw3d: (context, info) => local.draw3d(context, info) },
      { order: 50, order3d: 50, draw2d: (context, info) => goals.draw2d(context, info), draw3d: (context, info) => goals.waypoints3d(context, info) },
      { order3d: 70, draw3d: (context, info) => goals.goal3d(context, info) },
      new LocalizingHint(host),
    ];
  }

  private makeMenu(): SrfViz.PluginMenu<NavigationPanel> {
    const choices = [new ServerPluginChoice(this.host, t('srf-nav.navigation.planner'), 'planner_server'), new ServerPluginChoice(this.host, t('srf-nav.navigation.controller'), 'controller_server')];
    this.panel.choices = choices.map((choice) => choice.element);
    return {
      title: t('srf-nav.common.navigation'), route: 'targets', routeNote: t('srf-nav.navigation.goals_initialpose_waypoints_only_to'),
      factory: this.panel,
      connected: (_, panel) => { panel.ask ??= numberDialog(panel.parentElement!); for (const choice of choices) choice.start(); },
      disconnected: () => { for (const choice of choices) choice.stop(); },
    };
  }

  private fillPanel() {
    const { host, panel, goals } = this;
    panel.pose = InitialPose.of(host).button(host.window.document.createDocumentFragment(), (on) => { if (on) goals.choose(''); else this.show(); });
    panel.stop = () => this.stop();
    panel.single = (preview) => goals.single(preview);  // Enter 는 놓을 때 고른 쪽으로 보낸다 (GoalKeys)
    panel.addWaypoints = () => goals.toggle('waypoint');
    panel.sendWaypoints = (preview) => this.sendWaypoints(preview);
    panel.clearWaypoints = () => this.clearWaypoints();
    panel.applyCostmap = (values) => this.applyCostmap(values);
  }

  /** 가려져 있어도 듣는다: 다른 로봇을 고르면 고르던 목표가 남지 않아야 한다 */
  private listen() {
    const { host, panel } = this;
    new TargetLines(host, 'goal_status', '-', (lines) => panel.showTargets(lines));
    host.subscribe('slam_status', ({ data }) => { this.slamMode = String(data || 'idle'); this.show(); });
    host.subscribe('goal_status', ({ data }) => {
      this.heard++;
      const text = data || '-';
      panel.showStatus(text, /fail|error|abort|cancel/i.test(text) ? 'bad' : /succeed|reached|done|preview/i.test(text) ? 'ok' : 'warn');
    });
    host.references.subscribe(() => { this.slamMode = 'idle'; panel.showStatus('-'); this.goals.drop(); });
  }

  private show() { this.panel.show({ mode: this.goals.mode, posing: InitialPose.of(this.host).armed, waypoints: this.goals.waypoints.length, slam: this.slamMode }); }

  private async stop() {
    this.goals.drop();
    InitialPose.of(this.host).disarm();
    const { heard } = this, { ok, canceled } = await this.goals.cancel();
    if (ok && heard !== this.heard) return;  // goal_status came before the answer: it says more
    this.panel.showStatus(!ok ? t('srf-nav.navigation.some_robots_did_not_get') : canceled ? t('srf-nav.navigation.cancel_requested') : t('srf-nav.navigation.there_is_no_goal_to'), ok ? 'warn' : 'bad');
  }

  private async sendWaypoints(preview: boolean) {
    const { panel } = this, count = this.goals.waypoints.length;
    if (count === 0) { panel.showStatus(t('srf-nav.navigation.no_waypoints_click_the_map'), 'warn'); return; }
    if (this.slamMode !== 'localization') { panel.showStatus(t('srf-nav.navigation.load_a_map_first_localization_2'), 'warn'); return; }
    try {
      await this.goals.sendWaypoints(preview);
      panel.showStatus(preview ? t('srf-nav.navigation.preview_of_waypoints_the_robot_2', count) : t('srf-nav.navigation.started_with_waypoints_3', count), preview ? 'warn' : 'ok');
    } catch (error) {
      panel.showStatus(`navigation: ${(error as Error).message}`, 'bad');
    }
  }

  private async clearWaypoints() {
    this.goals.clearWaypoints();
    await this.goals.cancel();
    this.panel.showStatus(t('srf-nav.navigation.waypoints_cleared'), 'warn');
  }

  private async readCostmap() {
    try {
      this.panel.showCostmap(await this.settings.read());
    } catch (error) {
      this.panel.showStatus(t('srf-nav.navigation.cannot_read_the_costmap_values', (error as Error).message), 'warn');
    }
  }

  private async applyCostmap(values: CostmapValues) {
    try {
      await this.settings.write(values);
      this.panel.showStatus(t('srf-nav.navigation.costmap_changed'), 'ok');
      this.panel.showApplied(`g ${values.globalInflation} m / ${values.globalScaling} · l ${values.localInflation} m / ${values.localScaling} / ${values.localWidth}x${values.localHeight} m`);
    } catch (error) {
      this.panel.showStatus(t('srf-nav.navigation.costmap_not_changed_2', (error as Error).message), 'bad');
    }
  }
}
