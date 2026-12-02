/* Dependency-free tests of the actual browser tracking controller. */
const { test } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');

function fixture() {
  const nodes = new Map();
  const node = id => {
    if (!nodes.has(id)) nodes.set(id, { textContent: '', dataset: {}, hidden: false,
      setAttribute(name, value) { this[name] = value; },
      classList: { toggle() {} }, addEventListener() {} });
    return nodes.get(id);
  };
  const context = { window: {}, performance: { now: () => 1000 },
    document: { getElementById: node, querySelector: node, addEventListener() {} } };
  vm.createContext(context);
  vm.runInContext(fs.readFileSync(path.join(__dirname, '../anti_drone/web/static/map3d.js'), 'utf8'), context);
  const view = new context.window.GeographicMap3D();
  const sources = new Map();
  for (const name of ['city', 'training', 'site', 'route', 'trail', 'recent-trail', 'drone', 'reported', 'start-pin']) {
    sources.set(name === 'city' || name === 'training' ? name : 'aeris-' + name,
      { setData(data) { this.data = data; } });
  }
  const layouts = {}, camera = [], added = [];
  view.map = {
    getSource: id => sources.get(id), getLayer: () => true,
    setLayoutProperty(id, key, value) { layouts[id] = value; },
    jumpTo(value) { camera.push(value); }, resize() {},
    addSource(id, spec) { sources.set(id, spec); added.push(spec); }, addLayer() {},
    dragRotate: { disable() {}, enable() {} }, touchZoomRotate: { disableRotation() {}, enableRotation() {} },
  };
  const element = node('drone-marker');
  view.droneMarker = {
    setLngLat(value) { this.position = value; return this; },
    setRotation(value) { this.heading = value; return this; },
    addTo() { this.shown = true; return this; },
    remove() { this.shown = false; }, getElement: () => element,
  };
  view.ready = true;
  const state = {
    session_started: true, start_location_selected: true,
    config: { site: { buildings: [], default_start: [-125, -90, 22], protected_half_size: 50 } },
    latest: { p_reference: { x: 100, y: 50, z: 22 }, p_reported: { x: 500, y: 500, z: 22 },
      attitude: { yaw_deg: 0 }, velocity: { x: 3, y: 4, z: 0 }, e_k: 0 },
    history: { telemetry: [] }, waypoints: [],
  };
  return { view, state, nodes, node, sources, layouts, camera, added };
}

test('default is an offline, north-up 2D minimap', () => {
  const { view, added, camera } = fixture();
  assert.equal(view.viewMode, '2d'); assert.equal(view.streetMap, false);
  view.setViewMode('2d');
  assert.equal(camera[0].pitch, 0); assert.equal(camera[0].bearing, 0);
  assert.equal(added.length, 0);
});

test('moving reference position, not spoofed position, drives marker and live readings', () => {
  const { view, state, node } = fixture();
  view.update(state, true);
  const initial = [...view.droneMarker.position];
  assert.ok(Math.abs(initial[0] - (-73.9385 + 100 / (111319.490793 * Math.cos(40.8472 * Math.PI / 180)))) < 1e-10);
  assert.ok(Math.abs(initial[1] - (40.8472 + 50 / 111319.490793)) < 1e-10);
  assert.equal(view.droneMarker.heading, 90);
  assert.equal(node('minimap-altitude').textContent, '22.0 m');
  assert.equal(node('minimap-speed').textContent, '5.0 m/s');
  state.latest.p_reference.x += 25; state.latest.attitude.yaw_deg = 90;
  view.update(state, true);
  assert.ok(view.droneMarker.position[0] > initial[0]);
  assert.equal(view.droneMarker.heading, 0);
});

test('pan/follow changes the map camera without stopping the drone marker', () => {
  const { view, state, camera } = fixture();
  view.update(state, true); assert.ok(camera.at(-1).center);
  const count = camera.length; view.follow = false;
  state.latest.p_reference.x += 40; view.update(state, true);
  assert.equal(camera.length, count); assert.ok(view.droneMarker.shown);
});

test('standby and partial telemetry clear marker and stale readings', () => {
  const { view, state, node } = fixture();
  view.update(state, true); assert.ok(view.droneMarker.shown);
  state.session_started = false; state.start_location_selected = false;
  view.update(state, true);
  assert.equal(view.droneMarker.shown, false); assert.equal(node('minimap-altitude').textContent, '—');
  assert.doesNotThrow(() => view._updateLiveMarker({}, false));
});

test('2D/3D toggle preserves shared position and restores heading marker', () => {
  const { view, state, layouts } = fixture();
  view.update(state, true); const point = [...view.droneMarker.position];
  view.setViewMode('3d'); assert.equal(layouts.city, 'visible'); assert.equal(view.droneMarker.shown, false);
  view.setViewMode('2d'); assert.equal(layouts.city, 'none'); assert.equal(layouts['city-flat'], 'visible');
  assert.deepEqual([...view.droneMarker.position], point); assert.equal(view.droneMarker.shown, true);
});

test('recent path is bounded and clears between sessions', () => {
  const { view, state, sources } = fixture();
  state.history.telemetry = Array.from({ length: 200 }, (_, x) => ({ p_reference: { x, y: 0, z: 20 } }));
  view.update(state, true);
  assert.equal(sources.get('aeris-recent-trail').data.features[0].geometry.coordinates.length, 120);
  state.session_started = false; view.update(state, true);
  assert.equal(sources.get('aeris-recent-trail').data.features.length, 0);
});

test('online street tiles are opt-in, attributed, and reversible to offline geometry', () => {
  const { view, added, layouts, node } = fixture();
  assert.equal(added.length, 0);
  view.setStreetMap(true);
  assert.equal(added.length, 1); assert.equal(added[0].type, 'raster');
  assert.equal(node('map-street-attribution').hidden, false);
  assert.equal(layouts['city-flat'], 'none');
  view.setStreetMap(false);
  assert.equal(layouts['aeris-streets'], 'none'); assert.equal(layouts['city-flat'], 'visible');
  assert.equal(node('map-street-attribution').hidden, true);
  view.setStreetMap(true); assert.equal(added.length, 1);
});

test('expanded map can return to compact mode', () => {
  const { view, node } = fixture();
  view.setExpanded(true); assert.equal(node('map-expand')['aria-expanded'], 'true');
  view.setExpanded(false); assert.equal(node('map-expand')['aria-expanded'], 'false');
});

test('launch picking hint is removed during flight control', () => {
  const { view, node } = fixture();
  view.map.getCanvas = () => ({ style: {} });
  view.setStartPickMode(true); assert.equal(node('map-pick-hint').hidden, false);
  view.setStartPickMode(false); assert.equal(node('map-pick-hint').hidden, true);
});
