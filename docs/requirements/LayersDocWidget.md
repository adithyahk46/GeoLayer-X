# Layers Dock Widget

## Reference architecture: QGIS

The QGIS Layers panel is a view over a project-owned layer tree, not a separate
list of rendering layers:

1. `QgsProject::layerTreeRoot()` owns the hierarchical groups and layer nodes.
   The project layer registry owns the actual map layers.
2. `QgsLayerTreeRegistryBridge` synchronizes registry additions and removals
   with the tree and supports a configurable insertion point.
3. `QgsLayerTreeModel` exposes the tree to Qt's model/view framework. QGIS
   enables reorder, rename, visibility, expanded legend nodes, embedded widgets,
   and text formatting as model flags.
4. `QgsLayerTreeView` handles selection, expansion, drag/drop, context menus,
   and mapping between tree nodes and model indexes. A proxy model supplies
   filtering without changing the project's source tree.
5. `QgsLayerTreeMapCanvasBridge` derives the visible render-layer set and order
   from the tree and updates the map canvas. It coalesces updates and can
   preserve a custom render order independent of the displayed grouping.
6. `QgisApp::initLayerTreeView()` composes the dock, toolbar, model, view,
   context-menu provider, indicator providers, and canvas bridge. The app
   connects tree selection and node changes to active-layer, project-dirty,
   insertion-point, and canvas behavior.

QGIS adds app-specific indicators through separate providers rather than
embedding all status logic in the tree. Its providers cover filtered and
embedded layers, memory layers, notes, temporal state, missing CRS, offline
state, low-accuracy state, invalid data sources, and non-removable layers.
The view also supports default layer/group actions, symbology legend nodes,
visibility presets, layer filtering, and expand/collapse actions.

## GeoLayer-X implementation

### Ownership and integration

- `LayerManagerWidget` is a `DockWidgetPanels` dock created by `MainWindow` and
  added to the right dock area. The base dock registers its visibility action
  in the Dock Panels menu.
- `osgEarth::Map` remains the authoritative flat layer registry and render
  order. `LayerManagerMapCallback` adapts its add/remove/move notifications to
  queued Qt calls, retains the layer while a call is queued, and guards the
  widget with `QPointer`.
- The panel projects map layers into a `QTreeWidget`. Drag/drop flattens the
  visible layer rows in tree order and calls `Map::moveLayer` to apply that
  order to osgEarth. Layer additions and removals are reconciled from the map,
  so the panel does not become a second source of layer lifetime.
- The existing `Legends` checkbox remains the layer-row control and retains its
  layer actions (rename, zoom, remove, reorder, symbology, and model
  properties). Its map/manipulator context is refreshed when the displayed map
  node changes, including projection changes.

### User-facing behavior

- Display map layers in a selectable, internally reorderable tree.
- Create groups, group selected layers, rename groups, ungroup, and drag rows
  between groups. Group visibility controls all contained layers and reflects
  mixed child visibility with a partial check state.
- Filter layer and group names without removing nodes from the map.
- Provide expand/collapse controls and group-specific context actions.
- Retain the existing per-layer visibility checkbox and context menu. Layer
  tooltips expose the displayed name and current map-stack index.
- Update UI visibility from osgEarth layer callbacks on the Qt thread.

### Deliberate differences from QGIS

The current GeoLayer-X project model does not own a persistent layer-tree
object: the osgEarth map owns a flat layer list, and `.earth` serialization
does not currently serialize this widget's group layout. Groups therefore
organize the dock for the current map session and are not saved/reloaded as
project data. The implementation uses Qt's `QTreeWidget` rather than a separate
`QAbstractItemModel` plus proxy model; filtering only affects this view.

QGIS-specific diagnostics and editing facilities are not fabricated where
GeoLayer-X has no corresponding layer/project state. In particular, this
implementation does not yet provide QGIS's full symbol-legend tree, saved
visibility presets, embedded-widget registry, provider-based status indicators,
or a persistent registry/tree/canvas bridge. These require corresponding
GeoLayer-X model and rendering APIs before they can be faithfully reproduced.

## Acceptance criteria

- Layers shown in the dock are sourced from the current osgEarth map.
- Adding/removing map layers updates the tree safely on the Qt thread.
- Visibility changes affect the corresponding osgEarth visible layer.
- Reordering tree rows updates osgEarth render order, including rows nested in
  groups.
- Group visibility is recursive and reports mixed child state.
- Search hides non-matching rows without removing layers or changing their
  visibility.
- Existing layer-row context actions continue to operate after the view or map
  node changes.