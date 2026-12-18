import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'vite';
import React from 'react';
import { renderToStaticMarkup } from 'react-dom/server';

test('holder placement offers saved poses and numbered joint steps, including repeats', async () => {
  const server = await createServer({configFile:false,server:{middlewareMode:true,hmr:false},appType:'custom'});
  try {
    const {default:ScenePanel} = await server.ssrLoadModule('/web/src/panels/ScenePanel.jsx');
    const {defaultDocument,withProjectDock} = await server.ssrLoadModule('/web/src/document.js');
    const pose = {id:'saved',name:'Receiver',q:[0,1,1,0,0,0,0]};
    const doc = {...defaultDocument(), tool:'wingman',poses:[pose],steps:[
      {kind:'loop',id:'loop',count:2,steps:[{...pose,id:'step',kind:'move'},
        {kind:'delta_xyz',name:'Relative slide',id:'relative'}]}]};
    const render = (doc,locked) => renderToStaticMarkup(React.createElement(ScenePanel,{doc,locked}));
    const html = render(doc,false);
    assert.match(html,/value="saved">1 · Receiver/);
    assert.match(html,/value="step">Step 1.1 · Receiver/);
    assert.doesNotMatch(html,/Relative slide|Load docking pose/);
    const placed = render(withProjectDock(doc,pose),true);
    assert.match(placed,/Tool holder · Receiver/);
    assert.match(placed,/<select disabled=""/);
    assert.match(placed,/disabled="">Set holder/);
    assert.match(placed,/disabled="">Load docking pose/);
    assert.doesNotMatch(render({...doc,tool:'gripper'},false),/Set holder/);
  } finally { await server.close(); }
});

test('sequence movement options expose millimeter deltas and Home-relative joint targets with speed and tool controls', async () => {
  const server = await createServer({configFile:false,server:{middlewareMode:true,hmr:false},appType:'custom'});
  try {
    const {default:SequencePanel}=await server.ssrLoadModule('/web/src/panels/SequencePanel.jsx');
    const {defaultDocument,homePose}=await server.ssrLoadModule('/web/src/document.js');
    const q=homePose('wingman');
    const doc={...defaultDocument(),tool:'wingman',q,steps:[
      {id:'joints',kind:'move',name:'Joint movement',q,tool_context:{tool:'wingman',tool_scene:null}},
      {id:'delta',kind:'delta_xyz',name:'Lift',delta_xyz:[.01,-.02,.03],speed:12,tool_context:{tool:'wingman',tool_scene:null}},
      {id:'pull',kind:'force_xyz',name:'Pull out',delta_xyz:[0,.05,0],force_n:35,tool_context:{tool:'wingman',tool_scene:null}}]};
    const html=renderToStaticMarkup(React.createElement(SequencePanel,{doc,q,online:true,ready:true,hardware:{phase:'disconnected'}}));
    assert.match(html,/<option value="delta_xyz">Move \(relative XYZ\)<\/option>/);
    assert.match(html,/<option value="move">Go to pose<\/option>/);
    assert.match(html,/GO TO POSE/);
    assert.match(html,/MOVE · RELATIVE XYZ/);
    assert.match(html,/<option value="force_xyz">Force move<\/option>/);
    assert.match(html,/FORCE MOVE/);
    assert.match(html,/aria-label="Step 3 force newtons"[^>]*value="35"/);
    assert.match(html,/<select aria-label="Step 3 press to seat"/);
    assert.match(html,/aria-label="Step 3 press force newtons"[^>]*placeholder="35"[^>]*value=""/);
    assert.match(html,/<option value="auto" selected="">Auto \(when returning the tool\)<\/option>/);
    assert.doesNotMatch(html,/Step 2 press to seat/);
    assert.match(html,/aria-label="Step 3 delta Y millimeters"[^>]*max="100"[^>]*value="50"/);
    assert.match(html,/aria-label="Tool for step 3"/);
    assert.match(html,/Edit pose · from Home/);
    for(let i=1;i<=6;i++) assert.match(html,new RegExp(`aria-label="Step 1 joint ${i} degrees"[^>]*value="0"`));
    assert.doesNotMatch(html,/Step 1 finger millimeters|Gripper action/);
    for(const [axis,value] of [['X',10],['Y',-20],['Z',30]])
      assert.match(html,new RegExp(`aria-label="Step 2 delta ${axis} millimeters"[^>]*value="${value}"`));
    assert.match(html,/aria-label="Step 2 custom speed"/);
    assert.match(html,/aria-label="Tool for step 2"/);
    assert.match(html,/<button class="primary full">◇ Plan sequence/);
    const locked=renderToStaticMarkup(React.createElement(SequencePanel,{doc,q,locked:true,hardware:{phase:'running'}}));
    assert.match(locked,/aria-label="Step 2 delta Z millimeters"[^>]*disabled=""/);
  } finally {await server.close();}
});
