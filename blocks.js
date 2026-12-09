// ---------------------------------------------------------------- blocks (Scratch-style, Blockly zelos renderer)
// Gyzmo block palette: Scratch's idea of one colour per family, tuned around the brand purple and yellow.
const C = { motion: '#6B4FD8', grip: '#9B6CF0', tools: '#C24FC9', look: '#E45C93', events: '#F2B000', control: '#F28A1E', sense: '#2FA3C7', ops: '#36A86B', vars: '#E05A3A' };
const PLACES = [['spot 1', 'spot 1'], ['spot 2', 'spot 2'], ['spot 3', 'spot 3'], ['pad 1', 'pad 1'], ['pad 2', 'pad 2'], ['bin', 'bin'], ['home', 'home']];
const THINGS = [['red block', 'red block'], ['blue block', 'blue block'], ['yellow block', 'yellow block'], ['green ball', 'green ball'], ['jug', 'jug'], ['cup', 'cup']];
const POUR_TO = [['cup', 'cup'], ['bin', 'bin'], ['pad 1', 'pad 1'], ['pad 2', 'pad 2'], ['spot 1', 'spot 1'], ['spot 2', 'spot 2'], ['spot 3', 'spot 3']];
const HOLDERS = [['cup', 'cup'], ['jug', 'jug'], ['bin', 'bin']];
const TARGETS = THINGS.concat(PLACES.filter(p => p[0] !== 'home'));
const JOINTS = [1, 2, 3, 4, 5, 6].map(i => [`J${i}`, String(i - 1)]);
const num = (name, v) => ({ type: 'input_value', name, check: 'Number' });
Blockly.defineBlocksWithJsonArray([
  { type: 'g_flag', message0: 'when %1 clicked', args0: [{ type: 'field_label_serializable', text: '⚑' }], nextStatement: null, colour: C.events, hat: 'cap', tooltip: 'Run the blocks below when you press Run' },
  { type: 'g_home', message0: 'go home', previousStatement: null, nextStatement: null, colour: C.motion },
  { type: 'g_above', message0: 'move above %1', args0: [{ type: 'field_dropdown', name: 'P', options: TARGETS.concat([['home', 'home']]) }], previousStatement: null, nextStatement: null, colour: C.motion },
  { type: 'g_xyz', message0: 'move to x %1 y %2 z %3', args0: [num('X'), num('Y'), num('Z')], inputsInline: true, previousStatement: null, nextStatement: null, colour: C.motion, tooltip: 'Millimetres. z is height above the table.' },
  { type: 'g_by', message0: 'move by x %1 y %2 z %3', args0: [num('X'), num('Y'), num('Z')], inputsInline: true, previousStatement: null, nextStatement: null, colour: C.motion },
  { type: 'g_joint_to', message0: 'turn joint %1 to %2 degrees', args0: [{ type: 'field_dropdown', name: 'J', options: JOINTS }, num('D')], inputsInline: true, previousStatement: null, nextStatement: null, colour: C.motion },
  { type: 'g_joint_by', message0: 'turn joint %1 by %2 degrees', args0: [{ type: 'field_dropdown', name: 'J', options: JOINTS }, num('D')], inputsInline: true, previousStatement: null, nextStatement: null, colour: C.motion },
  { type: 'g_speed', message0: 'set speed to %1 %%', args0: [num('S')], inputsInline: true, previousStatement: null, nextStatement: null, colour: C.motion },
  { type: 'g_open', message0: 'open gripper', previousStatement: null, nextStatement: null, colour: C.grip },
  { type: 'g_close', message0: 'close gripper', previousStatement: null, nextStatement: null, colour: C.grip },
  { type: 'g_grip', message0: 'set gripper to %1 mm', args0: [num('W')], inputsInline: true, previousStatement: null, nextStatement: null, colour: C.grip },
  { type: 'g_pick', message0: 'pick up %1', args0: [{ type: 'field_dropdown', name: 'O', options: THINGS }], previousStatement: null, nextStatement: null, colour: C.grip },
  { type: 'g_place', message0: 'place on %1', args0: [{ type: 'field_dropdown', name: 'P', options: TARGETS }], previousStatement: null, nextStatement: null, colour: C.grip },
  { type: 'g_pour', message0: 'pour jug into %1', args0: [{ type: 'field_dropdown', name: 'P', options: POUR_TO }], previousStatement: null, nextStatement: null, colour: C.grip, tooltip: 'Hold the jug first. Gyzmo tips it slowly over the target.' },
  { type: 'g_water', message0: 'water in %1 (%%)', args0: [{ type: 'field_dropdown', name: 'C', options: HOLDERS }], output: 'Number', colour: C.sense, tooltip: 'How much of the water is in there, from 0 to 100' },
  { type: 'g_tool', message0: 'change tool to %1', args0: [{ type: 'field_dropdown', name: 'T', options: [['gripper A (flat)', 'A'], ['gripper B (V-groove)', 'B']] }], previousStatement: null, nextStatement: null, colour: C.tools },
  { type: 'g_park', message0: 'put tool back in rack', previousStatement: null, nextStatement: null, colour: C.tools },
  { type: 'g_say', message0: 'show %1 on screen', args0: [{ type: 'input_value', name: 'T' }], inputsInline: true, previousStatement: null, nextStatement: null, colour: C.look },
  { type: 'g_wait', message0: 'wait %1 seconds', args0: [num('S')], inputsInline: true, previousStatement: null, nextStatement: null, colour: C.control },
  { type: 'g_forever', message0: 'forever %1 %2', args0: [{ type: 'input_dummy' }, { type: 'input_statement', name: 'DO' }], previousStatement: null, colour: C.control },
  { type: 'g_join', message0: 'join %1 %2', args0: [{ type: 'input_value', name: 'A' }, { type: 'input_value', name: 'B' }], inputsInline: true, output: 'String', colour: C.ops },
  { type: 'g_holding', message0: 'holding something?', output: 'Boolean', colour: C.sense },
  { type: 'g_holding_what', message0: 'thing I’m holding', output: 'String', colour: C.sense },
  { type: 'g_tool_now', message0: 'tool fitted', output: 'String', colour: C.sense },
  { type: 'g_pos', message0: 'gripper %1 position', args0: [{ type: 'field_dropdown', name: 'A', options: [['x', 'x'], ['y', 'y'], ['z', 'z']] }], output: 'Number', colour: C.sense },
  { type: 'g_jointval', message0: 'joint %1 angle', args0: [{ type: 'field_dropdown', name: 'J', options: JOINTS }], output: 'Number', colour: C.sense },
  { type: 'g_isat', message0: '%1 is on %2 ?', args0: [{ type: 'field_dropdown', name: 'O', options: THINGS }, { type: 'field_dropdown', name: 'P', options: TARGETS }], output: 'Boolean', colour: C.sense },
]);
const G = javascript.javascriptGenerator, O = javascript.Order;
const v = (b, n, d = '0') => G.valueToCode(b, n, O.NONE) || d;
const q = s => JSON.stringify(s);
Object.assign(G.forBlock, {
  g_flag: () => '',
  g_home: () => 'await api.home();\n',
  g_above: b => `await api.moveAbove(${q(b.getFieldValue('P'))});\n`,
  g_xyz: b => `await api.moveXYZ(${v(b, 'X')}, ${v(b, 'Y')}, ${v(b, 'Z')});\n`,
  g_by: b => `await api.moveBy(${v(b, 'X')}, ${v(b, 'Y')}, ${v(b, 'Z')});\n`,
  g_joint_to: b => `await api.setJoint(${b.getFieldValue('J')}, ${v(b, 'D')});\n`,
  g_joint_by: b => `await api.changeJoint(${b.getFieldValue('J')}, ${v(b, 'D')});\n`,
  g_speed: b => `api.setSpeed(${v(b, 'S', '100')});\n`,
  g_open: () => 'await api.open();\n',
  g_close: () => 'await api.close();\n',
  g_grip: b => `await api.gripTo(${v(b, 'W', '30')});\n`,
  g_pick: b => `await api.pickUp(${q(b.getFieldValue('O'))});\n`,
  g_place: b => `await api.placeOn(${q(b.getFieldValue('P'))});\n`,
  g_pour: b => `await api.pourInto(${q(b.getFieldValue('P'))});\n`,
  g_water: b => [`api.waterIn(${q(b.getFieldValue('C'))})`, O.FUNCTION_CALL],
  g_tool: b => `await api.changeTool(${q(b.getFieldValue('T'))});\n`,
  g_park: () => 'await api.changeTool(null);\n',
  g_say: b => `api.say(${v(b, 'T', "''")});\nawait api.wait(0.6);\n`,
  g_wait: b => `await api.wait(${v(b, 'S', '1')});\n`,
  g_forever: b => `while (true) {\nawait api.tick();\n${G.statementToCode(b, 'DO')}}\n`,
  g_join: b => [`String(${v(b, 'A', "''")}) + String(${v(b, 'B', "''")})`, O.ADDITION],
  g_holding: () => ['api.holding()', O.FUNCTION_CALL],
  g_holding_what: () => ['api.holdingName()', O.FUNCTION_CALL],
  g_tool_now: () => ['api.tool()', O.FUNCTION_CALL],
  g_pos: b => [`api.pos(${q(b.getFieldValue('A'))})`, O.FUNCTION_CALL],
  g_jointval: b => [`api.joint(${b.getFieldValue('J')})`, O.FUNCTION_CALL],
  g_isat: b => [`api.isAt(${q(b.getFieldValue('O'))}, ${q(b.getFieldValue('P'))})`, O.FUNCTION_CALL],
});
G.INFINITE_LOOP_TRAP = 'await api.tick();\n';
const sh = (type, inputs = {}) => ({ kind: 'block', type, inputs: Object.fromEntries(Object.entries(inputs).map(([k, n]) => [k, { shadow: { type: 'math_number', fields: { NUM: n } } }])) });
const toolbox = { kind: 'categoryToolbox', contents: [
  { kind: 'category', name: 'Events', colour: C.events, contents: [{ kind: 'block', type: 'g_flag' }] },
  { kind: 'category', name: 'Motion', colour: C.motion, contents: [
    { kind: 'block', type: 'g_home' }, { kind: 'block', type: 'g_above' },
    sh('g_xyz', { X: 450, Y: 0, Z: 120 }), sh('g_by', { X: 0, Y: 0, Z: 50 }),
    sh('g_joint_to', { D: 30 }), sh('g_joint_by', { D: 15 }), sh('g_speed', { S: 50 }) ] },
  { kind: 'category', name: 'Gripper', colour: C.grip, contents: [
    { kind: 'block', type: 'g_pick' }, { kind: 'block', type: 'g_place' }, { kind: 'block', type: 'g_pour' },
    { kind: 'block', type: 'g_open' }, { kind: 'block', type: 'g_close' }, sh('g_grip', { W: 30 }) ] },
  { kind: 'category', name: 'Tools', colour: C.tools, contents: [{ kind: 'block', type: 'g_tool' }, { kind: 'block', type: 'g_park' }] },
  { kind: 'category', name: 'Looks', colour: C.look, contents: [{ kind: 'block', type: 'g_say', inputs: { T: { shadow: { type: 'text', fields: { TEXT: 'Hello!' } } } } }] },
  { kind: 'category', name: 'Control', colour: C.control, contents: [
    sh('g_wait', { S: 1 }), { kind: 'block', type: 'controls_repeat_ext', inputs: { TIMES: { shadow: { type: 'math_number', fields: { NUM: 3 } } } } },
    { kind: 'block', type: 'g_forever' }, { kind: 'block', type: 'controls_if' }, { kind: 'block', type: 'controls_if', extraState: { hasElse: true } },
    { kind: 'block', type: 'controls_whileUntil', fields: { MODE: 'UNTIL' } } ] },
  { kind: 'category', name: 'Sensing', colour: C.sense, contents: [
    { kind: 'block', type: 'g_holding' }, { kind: 'block', type: 'g_isat' }, { kind: 'block', type: 'g_water' }, { kind: 'block', type: 'g_holding_what' }, { kind: 'block', type: 'g_tool_now' },
    { kind: 'block', type: 'g_pos' }, { kind: 'block', type: 'g_jointval' } ] },
  { kind: 'category', name: 'Operators', colour: C.ops, contents: [
    { kind: 'block', type: 'math_arithmetic' }, { kind: 'block', type: 'math_random_int', inputs: { FROM: { shadow: { type: 'math_number', fields: { NUM: 1 } } }, TO: { shadow: { type: 'math_number', fields: { NUM: 10 } } } } },
    { kind: 'block', type: 'logic_compare' }, { kind: 'block', type: 'logic_operation' }, { kind: 'block', type: 'logic_negate' },
    { kind: 'block', type: 'math_number' }, { kind: 'block', type: 'text' }, { kind: 'block', type: 'g_join', inputs: { A: { shadow: { type: 'text', fields: { TEXT: 'apple ' } } }, B: { shadow: { type: 'text', fields: { TEXT: 'banana' } } } } } ] },
  { kind: 'category', name: 'Variables', colour: C.vars, custom: 'VARIABLE' },
] };
const theme = Blockly.Theme.defineTheme('gyzmo', {
  base: Blockly.Themes.Classic,
  fontStyle: { family: 'Rubik, system-ui, sans-serif', weight: '600', size: 12 },
  componentStyles: { workspaceBackgroundColour: '#FFFFFF', toolboxBackgroundColour: '#1E1233', toolboxForegroundColour: '#FFFFFF', flyoutBackgroundColour: '#F1EEF7', flyoutOpacity: 1, scrollbarColour: '#CFC6E8' },
});
const ws = Blockly.inject('blocks', { toolbox, renderer: 'zelos', theme, media: 'vendor/blockly/media/', trashcan: true, zoom: { controls: true, wheel: true, startScale: 0.8 }, grid: { spacing: 24, length: 2, colour: '#ECE8F4', snap: true }, move: { scrollbars: true, drag: true, wheel: false } });

// ---------------------------------------------------------------- examples
const prog = steps => ({ blocks: { languageVersion: 0, blocks: [chainBlocks([{ type: 'g_flag' }, ...steps], 40, 40)] } });
function chainBlocks(list, x, y) {
  const [first, ...rest] = list;
  const b = { ...first }; if (x !== undefined) { b.x = x; b.y = y; }
  if (rest.length) b.next = { block: chainBlocks(rest) };
  return b;
}
const numIn = n => ({ shadow: { type: 'math_number', fields: { NUM: n } } });
const sh2 = (type, ins) => ({ type, inputs: Object.fromEntries(Object.entries(ins).map(([k, v]) => [k, numIn(v)])) });
const EX = {
  stack: prog([
    { type: 'g_say', inputs: { T: { shadow: { type: 'text', fields: { TEXT: 'Let’s build a tower!' } } } } },
    { type: 'g_pick', fields: { O: 'blue block' } }, { type: 'g_place', fields: { P: 'red block' } },
    { type: 'g_pick', fields: { O: 'yellow block' } }, { type: 'g_place', fields: { P: 'blue block' } },
    { type: 'g_home' },
    { type: 'g_say', inputs: { T: { shadow: { type: 'text', fields: { TEXT: 'Tower built!' } } } } },
  ]),
  sort: prog([
    { type: 'g_pick', fields: { O: 'red block' } }, { type: 'g_place', fields: { P: 'bin' } },
    { type: 'g_pick', fields: { O: 'blue block' } }, { type: 'g_place', fields: { P: 'bin' } },
    { type: 'g_pick', fields: { O: 'yellow block' } }, { type: 'g_place', fields: { P: 'pad 2' } },
    { type: 'g_home' },
  ]),
  ball: prog([
    { type: 'g_say', inputs: { T: { shadow: { type: 'text', fields: { TEXT: 'Balls need the V-groove gripper' } } } } },
    { type: 'g_tool', fields: { T: 'B' } },
    { type: 'g_pick', fields: { O: 'green ball' } }, { type: 'g_place', fields: { P: 'pad 1' } },
    { type: 'g_tool', fields: { T: 'A' } }, { type: 'g_home' },
  ]),
  pour: prog([
    { type: 'g_say', inputs: { T: { shadow: { type: 'text', fields: { TEXT: 'Careful now…' } } } } },
    { type: 'g_pick', fields: { O: 'jug' } }, { type: 'g_pour', fields: { P: 'cup' } }, { type: 'g_place', fields: { P: 'pad 1' } },
    { type: 'g_say', inputs: { T: { block: { type: 'g_join', inputs: {
      A: { shadow: { type: 'text', fields: { TEXT: 'The cup is ' } } },
      B: { block: { type: 'g_join', inputs: { A: { block: { type: 'g_water', fields: { C: 'cup' } } }, B: { shadow: { type: 'text', fields: { TEXT: '% full' } } } } } } } } } } },
  ]),
  drop: prog([
    { type: 'g_pick', fields: { O: 'red block' } },
    sh2('g_by', { X: 0, Y: 0, Z: 150 }),
    { type: 'g_say', inputs: { T: { shadow: { type: 'text', fields: { TEXT: 'Letting go in 3, 2, 1…' } } } } },
    { type: 'g_open' }, sh2('g_wait', { S: 1 }),
    { type: 'g_say', inputs: { T: { shadow: { type: 'text', fields: { TEXT: 'Gravity wins!' } } } } },
    { type: 'g_home' },
  ]),
  wave: prog([
    { type: 'controls_repeat_ext', inputs: { TIMES: numIn(3), DO: { block: chainBlocks([
      { type: 'g_joint_to', fields: { J: '0' }, inputs: { D: numIn(25) } },
      { type: 'g_joint_to', fields: { J: '4' }, inputs: { D: numIn(-20) } },
      { type: 'g_joint_to', fields: { J: '4' }, inputs: { D: numIn(-95) } },
      { type: 'g_joint_to', fields: { J: '0' }, inputs: { D: numIn(-25) } }]) } } },
    { type: 'g_home' },
    { type: 'g_say', inputs: { T: { shadow: { type: 'text', fields: { TEXT: 'Hello from Gyzmo!' } } } } },
  ]),
};
function load(name) { ws.clear(); Blockly.serialization.workspaces.load(EX[name], ws); }
load('stack');
document.getElementById('examples').addEventListener('change', e => { if (e.target.value) { load(e.target.value); e.target.value = ''; } });

// ---------------------------------------------------------------- run buttons
// every "when flag clicked" script runs at the same time, like in Scratch
function codeFor() {
  G.init(ws);
  const hats = ws.getTopBlocks(true).filter(b => b.type === 'g_flag');
  const threads = [];
  for (const h of hats) { const nxt = h.getNextBlock(); if (nxt) threads.push(G.blockToCode(nxt)); }
  if (!threads.length) return '';
  return G.finish('await api.all([\n' + threads.map(t => 'async () => {\n' + t + '}').join(',\n') + '\n]);\n');
}
document.getElementById('run').addEventListener('click', () => {
  const code = codeFor();
  if (!code.trim()) { document.getElementById('say').textContent = 'Add blocks under “when ⚑ clicked” first.'; return; }
  window.gyzmo.run(code);
});
document.getElementById('stop').addEventListener('click', () => window.gyzmo.stop());
document.getElementById('reset').addEventListener('click', () => window.gyzmo.reset());
document.getElementById('speed').addEventListener('change', e => window.gyzmo.setSpeed(+e.target.value));
window.gyzmoBlocks = { ws, load, resize() { Blockly.svgResize(ws); } };
window.gyzmo && window.gyzmo.setSpeed(+document.getElementById('speed').value);
