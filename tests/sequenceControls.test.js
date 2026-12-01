import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'vite';
import React from 'react';
import { renderToStaticMarkup } from 'react-dom/server';

test('legacy XY steps survive recovery but block Studio planning until removed', async () => {
  const server = await createServer({configFile:false, server:{middlewareMode:true, hmr:false}, appType:'custom'});
  try {
    const {default:SequencePanel} = await server.ssrLoadModule('/web/src/panels/SequencePanel.jsx');
    const {defaultDocument, validateDocument} = await server.ssrLoadModule('/web/src/document.js');
    const saved = {...defaultDocument(), steps:[{kind:'linear_xy',name:'Old move',delta_xy:[.02,.01]}]};
    const doc = validateDocument(saved);
    assert.deepEqual(doc.steps[0].delta_xy, saved.steps[0].delta_xy);
    const props = {doc, q:doc.q, online:true, ready:true, hardware:{phase:'disconnected'}};
    const html = renderToStaticMarkup(React.createElement(SequencePanel, props));
    assert.match(html, /Remove legacy Linear XY steps to plan/);
    assert.match(html, /<button[^>]*disabled=""[^>]*>◇ Plan sequence/);
    assert.match(html, /aria-label="Remove step 1"/);
    assert.doesNotMatch(html, /＋ Linear XY|out-and-back|delta X|delta Y/);
    const withoutXY = {...doc,steps:[{kind:'wait',id:'wait',name:'Wait',seconds:1}]};
    const cleared = renderToStaticMarkup(React.createElement(SequencePanel, {...props,doc:withoutXY}));
    assert.match(cleared, /<button class="primary full">◇ Plan sequence/);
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
      {id:'delta',kind:'delta_xyz',name:'Lift',delta_xyz:[.01,-.02,.03],speed:12,tool_context:{tool:'wingman',tool_scene:null}}]};
    const html=renderToStaticMarkup(React.createElement(SequencePanel,{doc,q,online:true,ready:true,hardware:{phase:'disconnected'}}));
    assert.match(html,/<option value="delta_xyz">Delta XYZ<\/option>/);
    assert.match(html,/<option value="move">Joint movement<\/option>/);
    assert.match(html,/Edit joint target · from Home/);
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
