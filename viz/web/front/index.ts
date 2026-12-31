import { MapEditorPlugin } from './mapeditor/MapEditorPlugin.ts';
import type { MapEditorHost } from './mapeditor/MapEditorHost.ts';
import type { NavigationHost } from './navigation/NavigationHost.ts';
import { NavigationPlugin } from './navigation/NavigationPlugin.ts';
import { SlamPlugin, type SlamHost } from './slam/SlamPlugin.ts';

export default {
  slam: (host: SlamHost) => new SlamPlugin(host),
  navigation: (host: NavigationHost) => new NavigationPlugin(host),
  mapeditor: (host: MapEditorHost) => new MapEditorPlugin(host),
};
